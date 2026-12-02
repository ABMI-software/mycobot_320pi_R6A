import { DatePipe } from '@angular/common';
import { ChangeDetectionStrategy, Component, DestroyRef, computed, inject, signal } from '@angular/core';
import { takeUntilDestroyed } from '@angular/core/rxjs-interop';
import { COORDS, CoordAxis, CoordMode, JOINTS, SPEED } from '../../core/robot/robot.config';
import { RobotService } from '../../core/robot/robot.service';
import { Icon } from '../../shared/icon/icon';

/** Ce que la page règle : les angles des axes (send_angles) ou la position de l'outil (send_coords). */
export type Target = 'angles' | 'coords';

type Axis = CoordAxis;

const JOINT_AXES: readonly Axis[] = JOINTS.map((joint): Axis => ({ ...joint, unit: '°' }));

/** Couleurs des axes cartésiens : X rouge, Y vert, Z bleu, comme dans RViz ; chaque rotation reprend son axe. */
const COORD_COLORS = [1, 3, 4, 1, 3, 4];

const format = (value: number, unit: Axis['unit']) => (unit === '°' ? `${value}°` : `${value} mm`);

/** Position d'une valeur entre les limites de l'axe, de 0 (min) à 1 (max). */
const ratio = (axis: Axis, value: number) =>
  (Math.min(Math.max(value, axis.min), axis.max) - axis.min) / (axis.max - axis.min);

/** Six valeurs en cours de réglage, et la référence qui sert à repérer les modifications. */
class AxisDraft {
  readonly values = signal<number[]>([]);
  /** Valeurs du dernier envoi réussi ou de la dernière lecture. */
  readonly reference = signal<number[]>([]);
  /** Heure de la dernière lecture ; null quand les valeurs ne reflètent plus le bras. */
  readonly readAt = signal<Date | null>(null);
  readonly everRead = signal(false);

  readonly rows = computed(() => {
    const values = this.values();
    const reference = this.reference();
    return this.axes.map((axis, index) => {
      const value = values[index];
      return {
        axis,
        index,
        value,
        color: `var(--joint-${this.colors[index]})`,
        changed: value !== reference[index],
        zero: ratio(axis, 0),
        fill: ratio(axis, Number.isFinite(value) ? value : 0),
        limits: axis.unit === '°' ? `${axis.min}° … ${axis.max}°` : `${axis.min} … ${axis.max} mm`,
        zeroLabel: format(0, axis.unit),
        step: format(1, axis.unit),
        bigStep: format(10, axis.unit),
        unitWord: axis.unit === '°' ? 'degrés' : 'millimètres',
      };
    });
  });

  readonly changedCount = computed(() => this.rows().filter((row) => row.changed).length);

  constructor(
    readonly axes: readonly Axis[],
    private readonly colors: readonly number[],
  ) {
    this.values.set(axes.map(() => 0));
    this.reference.set(axes.map(() => 0));
  }

  set(index: number, value: number): void {
    this.values.update((values) => values.map((v, i) => (i === index ? value : v)));
  }

  /** Décale un axe d'une unité (10 avec Maj), sans dépasser ses limites. */
  nudge(index: number, direction: 1 | -1, large: boolean): void {
    const { min, max } = this.axes[index];
    const current = this.values()[index];
    const next = (Number.isFinite(current) ? current : 0) + direction * (large ? 10 : 1);
    this.set(index, Math.min(Math.max(next, min), max));
  }

  revert(): void {
    this.values.set([...this.reference()]);
  }

  zero(): void {
    this.values.set(this.axes.map(() => 0));
  }

  /** Les valeurs lues sur le robot deviennent les valeurs affichées et la référence. */
  load(values: number[]): void {
    const rounded = values.map((value) => Math.round(value * 10) / 10);
    this.values.set(rounded);
    this.reference.set([...rounded]);
    this.readAt.set(new Date());
    this.everRead.set(true);
  }

  commit(): void {
    this.reference.set([...this.values()]);
  }
}

/**
 * Pilotage du bras, en angles (un curseur par axe) ou en position cartésienne de l'outil.
 * Les valeurs modifiées depuis le dernier envoi sont signalées jusqu'au prochain envoi.
 */
@Component({
  selector: 'app-joint-control',
  imports: [DatePipe, Icon],
  templateUrl: './joint-control.html',
  styleUrl: './joint-control.scss',
  changeDetection: ChangeDetectionStrategy.OnPush,
})
export class JointControl {
  protected readonly robot = inject(RobotService);
  private readonly destroyRef = inject(DestroyRef);
  protected readonly speedLimits = SPEED;

  protected readonly drafts: Record<Target, AxisDraft> = {
    angles: new AxisDraft(JOINT_AXES, [1, 2, 3, 4, 5, 6]),
    coords: new AxisDraft(COORDS, COORD_COLORS),
  };
  protected readonly target = signal<Target>('angles');
  protected readonly draft = computed(() => this.drafts[this.target()]);

  protected readonly speed = signal<number>(SPEED.default);
  protected readonly coordMode = signal<CoordMode>('linear');
  protected readonly error = signal<string | null>(null);
  protected readonly reading = signal(false);

  /** Une position à 0 mm n'a pas de sens : les champs cartésiens partent d'une lecture du robot. */
  protected readonly needsReading = computed(() => this.target() === 'coords' && !this.drafts.coords.everRead());
  protected readonly speedRatio = computed(() => (this.speed() - SPEED.min) / (SPEED.max - SPEED.min));

  protected selectTarget(target: Target): void {
    this.target.set(target);
    this.error.set(null);
  }

  protected revert(): void {
    this.draft().revert();
    this.error.set(null);
  }

  protected send(): void {
    const target = this.target();
    const draft = this.drafts[target];
    const values = draft.values();
    this.run(() => {
      if (target === 'angles') {
        this.robot.sendAngles(values, this.speed());
      } else {
        this.robot.sendCoords(values, this.speed(), this.coordMode());
      }
      draft.commit();
      // Le bras bouge : l'autre jeu de valeurs ne reflète plus sa pose.
      this.drafts[target === 'angles' ? 'coords' : 'angles'].readAt.set(null);
    });
  }

  /** Envoie directement les six axes à 0°, à la vitesse choisie (go_zero imposerait 30 côté Pi). */
  protected sendZero(): void {
    this.drafts.angles.zero();
    this.send();
  }

  protected goHome(): void {
    this.run(() => {
      this.robot.goHome();
      this.drafts.angles.readAt.set(null);
      this.drafts.coords.readAt.set(null);
    });
  }

  /** Remplit l'onglet ouvert avec la pose réelle du bras, qui devient la référence des modifications. */
  protected readPose(): void {
    const draft = this.draft();
    const request$ = this.target() === 'angles' ? this.robot.readAngles() : this.robot.readCoords();
    this.error.set(null);
    this.reading.set(true);
    request$.pipe(takeUntilDestroyed(this.destroyRef)).subscribe({
      next: (values) => {
        draft.load(values);
        this.reading.set(false);
      },
      error: (e: unknown) => {
        this.error.set(e instanceof Error ? e.message : String(e));
        this.reading.set(false);
      },
    });
  }

  /** Exécute une commande et affiche son erreur éventuelle (validation, coupure réseau). */
  private run(command: () => void): void {
    try {
      command();
      this.error.set(null);
    } catch (e) {
      this.error.set(e instanceof Error ? e.message : String(e));
    }
  }
}
