import { DatePipe } from '@angular/common';
import {
  ChangeDetectionStrategy,
  Component,
  DestroyRef,
  ElementRef,
  computed,
  effect,
  inject,
  signal,
  untracked,
  viewChild,
} from '@angular/core';
import { takeUntilDestroyed } from '@angular/core/rxjs-interop';
import { RouterLink } from '@angular/router';
import { Subject, catchError, finalize, map, of, retry, switchMap, throwError, timer } from 'rxjs';
import { JOINTS } from '../../core/robot/robot.config';
import { RobotService, RobotSilentError } from '../../core/robot/robot.service';
import { RosNotConnectedError } from '../../core/ros/ros-client';
import { Icon } from '../../shared/icon/icon';

/** Dernier ordre accusé par la Pi. La Pi ne sait pas renvoyer l'état réel des servos. */
export type ServoState = 'locked' | 'released' | 'unknown';

/** Résultat du dernier sondage de la Pi (get_angles). */
type PiLink = 'unknown' | 'ok' | 'silent' | 'error';

type ProbeResult = { angles: number[] } | { error: unknown };

const PROBE_TIMEOUT_MS = 3000;

/**
 * Tant que la Pi se tait (pendant son démarrage, typiquement), on la resonde à ce rythme.
 * Une fois qu'elle répond, on ne la resonde plus : chaque réponse s'afficherait en notification.
 */
const RETRY_DELAY_MS = 5000;

const signed = (value: number) => `${value > 0 ? '+' : ''}${value.toFixed(1)}°`;

/**
 * Mise en route d'une séance (équivalent web de scripts/servos_gui.py) : relâcher les servos pour
 * placer le bras à la main, puis les fixer avant de le piloter.
 */
@Component({
  selector: 'app-servos',
  imports: [DatePipe, Icon, RouterLink],
  templateUrl: './servos.html',
  styleUrl: './servos.scss',
  host: { '(document:keydown.escape)': 'cancelRelease()' },
  changeDetection: ChangeDetectionStrategy.OnPush,
})
export class Servos {
  protected readonly robot = inject(RobotService);
  private readonly destroyRef = inject(DestroyRef);
  protected readonly retrySeconds = RETRY_DELAY_MS / 1000;

  protected readonly link = signal<PiLink>('unknown');
  protected readonly linkError = signal<string | null>(null);
  protected readonly probing = signal(false);
  private readonly pose = signal<number[] | null>(null);
  protected readonly poseAt = signal<Date | null>(null);

  protected readonly servos = signal<ServoState>('unknown');
  protected readonly servosAt = signal<Date | null>(null);
  protected readonly pending = signal<ServoState | null>(null);
  protected readonly confirmingRelease = signal(false);
  protected readonly error = signal<string | null>(null);

  /** Comme servos_gui.py : pas de commande tant que la Pi n'a pas répondu au dernier sondage. */
  protected readonly canCommand = computed(
    () => this.robot.connected() && this.link() === 'ok' && this.pending() === null,
  );

  protected readonly poseRows = computed(() => {
    const pose = this.pose();
    return JOINTS.map((joint, index) => ({
      name: joint.name,
      label: joint.label,
      color: `var(--joint-${index + 1})`,
      value: pose ? signed(pose[index]) : '—',
    }));
  });

  /** Étape du déroulé d'une séance à faire maintenant : 1 relâcher et placer, 2 fixer, 3 piloter. */
  protected readonly step = computed(() => ({ unknown: 1, released: 2, locked: 3 })[this.servos()]);

  private readonly cancelButton = viewChild<ElementRef<HTMLButtonElement>>('cancelButton');
  private readonly probes = new Subject<void>();

  constructor() {
    this.probes
      .pipe(
        switchMap(() => {
          this.probing.set(true);
          return this.robot.readAngles(PROBE_TIMEOUT_MS).pipe(
            retry({
              delay: (e: unknown) => {
                if (!(e instanceof RobotSilentError)) {
                  return throwError(() => e);
                }
                this.link.set('silent');
                return timer(RETRY_DELAY_MS);
              },
            }),
            map((angles): ProbeResult => ({ angles })),
            catchError((error: unknown) => of<ProbeResult>({ error })),
            finalize(() => this.probing.set(false)),
          );
        }),
        takeUntilDestroyed(),
      )
      .subscribe((result) => this.onProbe(result));

    // Sonde à l'ouverture, puis à chaque retour de rosbridge.
    effect(() => {
      if (this.robot.connected()) {
        untracked(() => this.probe());
      }
    });

    // La confirmation s'ouvre avec le focus sur « Annuler » : Entrée ne relâche pas le bras par mégarde.
    effect(() => this.cancelButton()?.nativeElement.focus());
  }

  /** Lit la pose du bras, ce qui vérifie au passage que bridge_tour et la Pi répondent. */
  protected probe(): void {
    this.probes.next();
  }

  protected lock(): void {
    this.confirmingRelease.set(false);
    this.command('locked');
  }

  protected askRelease(): void {
    this.error.set(null);
    this.confirmingRelease.set(true);
  }

  protected cancelRelease(): void {
    this.confirmingRelease.set(false);
  }

  protected release(): void {
    this.confirmingRelease.set(false);
    this.command('released');
  }

  private command(target: 'locked' | 'released'): void {
    this.error.set(null);
    this.pending.set(target);
    this.robot
      .setServos(target === 'locked')
      .pipe(
        finalize(() => this.pending.set(null)),
        takeUntilDestroyed(this.destroyRef),
      )
      .subscribe({
        next: () => {
          this.servos.set(target);
          this.servosAt.set(new Date());
          this.probe();
        },
        error: (e: unknown) => this.error.set(e instanceof Error ? e.message : String(e)),
      });
  }

  private onProbe(result: ProbeResult): void {
    if ('angles' in result) {
      this.link.set('ok');
      this.linkError.set(null);
      this.pose.set(result.angles);
      this.poseAt.set(new Date());
    } else if (result.error instanceof RosNotConnectedError) {
      // Le bandeau « rosbridge injoignable » de la coque l'explique déjà ; on resondera à la reconnexion.
      this.link.set('unknown');
    } else {
      this.link.set('error');
      this.linkError.set(result.error instanceof Error ? result.error.message : String(result.error));
    }
  }
}
