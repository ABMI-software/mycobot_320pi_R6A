import { DatePipe, DecimalPipe } from '@angular/common';
import { ChangeDetectionStrategy, Component, computed, inject } from '@angular/core';
import { RosClient } from '../../core/ros/ros-client';
import { SIM_SCENE } from '../../core/sim-scene/sim-scene.config';
import { SimSceneService } from '../../core/sim-scene/sim-scene.service';
import { Icon, IconName } from '../../shared/icon/icon';

/** Ce que la scène fait en ce moment, pour l'en-tête d'état. */
type Phase = 'waiting' | 'busy' | 'ready' | 'failed';

const PHASES: Record<Phase, { label: string; icon: IconName; tag: string }> = {
  waiting: { label: 'Hors ligne', icon: 'activity', tag: 'tag-warn' },
  busy: { label: 'En cours', icon: 'refresh', tag: 'tag-info' },
  ready: { label: 'Prête', icon: 'check', tag: 'tag-ok' },
  failed: { label: 'Échec', icon: 'alert', tag: 'tag-danger' },
};

/**
 * Scène Gazebo « cube et bac rouges » (équivalent web de sim_scene_panel.py) :
 * randomiser les positions du cube et du bac, puis lancer une prise guidée par les caméras simulées.
 */
@Component({
  selector: 'app-sim-scene',
  imports: [DatePipe, DecimalPipe, Icon],
  templateUrl: './sim-scene.html',
  styleUrl: './sim-scene.scss',
  providers: [SimSceneService],
  changeDetection: ChangeDetectionStrategy.OnPush,
})
export class SimScene {
  protected readonly scene = inject(SimSceneService);
  protected readonly rosStatus = inject(RosClient).status;
  protected readonly launchCommand = SIM_SCENE.launch;
  protected readonly staleSeconds = SIM_SCENE.staleAfterMs / 1000;

  protected readonly phase = computed<Phase>(() => {
    if (this.rosStatus() !== 'connected' || !this.scene.live()) {
      return 'waiting';
    }
    if (this.scene.busy() || this.scene.pending()) {
      return 'busy';
    }
    return this.scene.history()[0]?.level === 'error' ? 'failed' : 'ready';
  });

  protected readonly phaseInfo = computed(() => PHASES[this.phase()]);

  protected readonly headline = computed(() => {
    if (this.rosStatus() !== 'connected') {
      return 'rosbridge injoignable.';
    }
    if (!this.scene.live()) {
      return this.scene.state() ? 'La simulation ne répond plus.' : 'En attente de la simulation…';
    }
    if (this.scene.pending()) {
      return 'Demande envoyée…';
    }
    return this.scene.state()?.message ?? '';
  });

  /** Étape à faire maintenant, mise en avant : la prise si la scène est prête pour elle, sinon le randomize. */
  protected readonly nextStep = computed(() => (this.scene.canPick() ? 'pick' : this.scene.ready() ? 'randomize' : null));

  /** La scène est libre mais a déjà servi : il faut la randomiser avant une nouvelle prise. */
  protected readonly needsRandomize = computed(() => this.scene.ready() && !this.scene.canPick());
}
