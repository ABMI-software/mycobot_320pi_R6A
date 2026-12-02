import { DestroyRef, Injectable, computed, inject, signal } from '@angular/core';
import { takeUntilDestroyed, toSignal } from '@angular/core/rxjs-interop';
import {
  EMPTY,
  Observable,
  concat,
  distinctUntilChanged,
  finalize,
  map,
  mergeMap,
  of,
  scan,
  share,
  switchMap,
  tap,
  throwError,
  timeout,
  timer,
} from 'rxjs';
import { FeedbackLevel } from '../robot/robot.service';
import { RosClient } from '../ros/ros-client';
import { SIM_SCENE } from './sim-scene.config';

/** État de la scène, tel que sim_scene_control le publie. */
export interface SceneState {
  /** Un randomize ou une prise est en cours : le contrôleur refuse toute autre demande. */
  busy: boolean;
  /** Une prise est possible. Faux après chaque prise, jusqu'au randomize suivant. */
  canPick: boolean;
  /** Phrase d'état du contrôleur, par exemple « Recherche de deux positions accessibles… ». */
  message: string;
  /** Position du bac rouge dans le monde Gazebo, en mètres. */
  bin: { x: number; y: number } | null;
}

export type SceneAction = 'randomize' | 'pick';

/** Un changement de phrase d'état, pour le journal de la scène. */
export interface SceneEvent {
  id: number;
  text: string;
  level: FeedbackLevel;
  at: Date;
}

/** Réponse std_srvs/srv/Trigger. */
interface TriggerResponse {
  success: boolean;
  message: string;
}

interface StringMessage {
  data: string;
}

const HISTORY_SIZE = 30;

/** Lit le JSON de control_state. Rend null s'il n'a pas la forme attendue : le message est alors ignoré. */
export function parseSceneState(data: string): SceneState | null {
  let value: unknown;
  try {
    value = JSON.parse(data);
  } catch {
    return null;
  }
  if (typeof value !== 'object' || value === null) {
    return null;
  }
  const { busy, can_pick, message, bin_xy } = value as Record<string, unknown>;
  if (typeof busy !== 'boolean' || typeof can_pick !== 'boolean' || typeof message !== 'string') {
    return null;
  }
  const bin =
    Array.isArray(bin_xy) && bin_xy.length === 2 && bin_xy.every((v) => Number.isFinite(v))
      ? { x: bin_xy[0] as number, y: bin_xy[1] as number }
      : null;
  return { busy, canPick: can_pick, message, bin };
}

/** « Échec : … » est le message d'une exception du contrôleur (process_pending). */
function eventLevel(state: SceneState): FeedbackLevel {
  if (/échec|impossible|indisponible/i.test(state.message)) {
    return 'error';
  }
  return state.busy ? 'info' : 'ok';
}

/**
 * Pilotage de la scène Gazebo « cube et bac rouges » (équivalent de sim_scene_panel.py).
 * À fournir dans les providers de la vue : l'abonnement à l'état s'arrête quand on la quitte.
 */
@Injectable()
export class SimSceneService {
  private readonly ros = inject(RosClient);
  private readonly destroyRef = inject(DestroyRef);
  private nextEventId = 0;

  /** Demande acceptée : le contrôleur est occupé, même si son état suivant n'est pas encore arrivé. */
  private readonly started = signal(false);

  private readonly states$: Observable<SceneState> = this.ros
    .subscribe<StringMessage>(SIM_SCENE.state.name, SIM_SCENE.state.type)
    .pipe(
      mergeMap(({ data }) => {
        const state = parseSceneState(data);
        return state ? of(state) : EMPTY;
      }),
      tap(() => this.started.set(false)),
      share(),
    );

  /** Dernier état reçu, null tant que le contrôleur n'a rien publié. */
  readonly state = toSignal(this.states$, { initialValue: null });
  readonly updatedAt = toSignal(this.states$.pipe(map(() => new Date())), { initialValue: null });

  /** Le contrôleur a publié dans les 10 dernières secondes : il publie chaque seconde quand il tourne. */
  readonly live = toSignal(
    this.states$.pipe(switchMap(() => concat(of(true), timer(SIM_SCENE.staleAfterMs).pipe(map(() => false))))),
    { initialValue: false },
  );

  /** Phrases d'état successives, la plus récente en premier. */
  readonly history = toSignal(
    this.states$.pipe(
      distinctUntilChanged((a, b) => a.message === b.message),
      map((state): SceneEvent => ({ id: this.nextEventId++, text: state.message, level: eventLevel(state), at: new Date() })),
      scan((log: SceneEvent[], event) => [event, ...log].slice(0, HISTORY_SIZE), []),
    ),
    { initialValue: [] },
  );

  /** Demande envoyée dont la réponse n'est pas encore arrivée. */
  readonly pending = signal<SceneAction | null>(null);

  /** Refus du contrôleur ou échec de l'appel, affiché jusqu'à la demande suivante. */
  readonly notice = signal<string | null>(null);

  readonly busy = computed(() => this.started() || (this.state()?.busy ?? false));

  /** Une demande peut partir : rosbridge connecté, contrôleur vivant, aucun mouvement en cours. */
  readonly ready = computed(
    () => this.ros.status() === 'connected' && this.live() && !this.busy() && this.pending() === null,
  );

  readonly canPick = computed(() => this.ready() && (this.state()?.canPick ?? false));

  request(action: SceneAction): void {
    if (!(action === 'pick' ? this.canPick() : this.ready())) {
      return;
    }
    const service = SIM_SCENE[action];
    this.pending.set(action);
    this.notice.set(null);
    this.ros
      .callService<Record<string, never>, TriggerResponse>(service.name, service.type, {})
      .pipe(
        timeout({
          first: SIM_SCENE.callTimeoutMs,
          with: () => throwError(() => new Error(`${service.name} n'a pas répondu.`)),
        }),
        finalize(() => this.pending.set(null)),
        takeUntilDestroyed(this.destroyRef),
      )
      .subscribe({
        next: ({ success, message }) => (success ? this.started.set(true) : this.notice.set(message)),
        error: (e: unknown) =>
          this.notice.set(`Simulation indisponible. ${e instanceof Error ? e.message : String(e)}`),
      });
  }
}
