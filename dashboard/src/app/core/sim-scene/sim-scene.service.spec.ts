import { TestBed } from '@angular/core/testing';
import { RosClient } from '../ros/ros-client';
import { FakeRosClient } from '../ros/testing/fake-ros-client';
import { SimSceneService, parseSceneState } from './sim-scene.service';

/** Un message /real_table/control_state, au format de sim_scene_control.py. */
const state = (busy: boolean, canPick: boolean, message: string) => ({
  data: JSON.stringify({ busy, can_pick: canPick, message, bin_xy: [0.31, -0.12] }),
});

describe('SimSceneService', () => {
  let ros: FakeRosClient;
  let scene: SimSceneService;

  beforeEach(() => {
    ros = new FakeRosClient();
    TestBed.configureTestingModule({ providers: [SimSceneService, { provide: RosClient, useValue: ros }] });
    scene = TestBed.inject(SimSceneService);
  });

  afterEach(() => vi.useRealTimers());

  it("n'autorise rien tant que le contrôleur n'a rien publié", () => {
    expect(scene.state()).toBeNull();
    expect(scene.live()).toBe(false);
    expect(scene.ready()).toBe(false);

    scene.request('randomize');

    expect(ros.serviceCalls).toEqual([]);
  });

  it("lit l'état publié et autorise randomize et prise quand la scène est libre", () => {
    ros.emit('/real_table/control_state', state(false, true, 'Prêt. Randomiser ou lancer la prise.'));

    expect(scene.state()).toEqual({
      busy: false,
      canPick: true,
      message: 'Prêt. Randomiser ou lancer la prise.',
      bin: { x: 0.31, y: -0.12 },
    });
    expect(scene.ready()).toBe(true);
    expect(scene.canPick()).toBe(true);
  });

  it('interdit une nouvelle prise tant que la scène n\'a pas été randomisée', () => {
    ros.emit('/real_table/control_state', state(false, false, 'red_cube : déposé'));

    scene.request('pick');

    expect(scene.ready()).toBe(true);
    expect(scene.canPick()).toBe(false);
    expect(ros.serviceCalls).toEqual([]);
  });

  it('appelle le service Trigger, puis bloque les commandes dès que la demande est acceptée', () => {
    ros.emit('/real_table/control_state', state(false, true, 'Prêt.'));

    scene.request('randomize');

    expect(ros.serviceCalls.map(({ service, serviceType, request }) => ({ service, serviceType, request }))).toEqual([
      { service: '/real_table/randomize', serviceType: 'std_srvs/srv/Trigger', request: {} },
    ]);
    expect(scene.pending()).toBe('randomize');
    expect(scene.ready()).toBe(false);

    ros.serviceCalls[0].respond({ success: true, message: 'Préparation des nouvelles positions…' });

    // Accepté mais état « busy » pas encore reçu : les boutons restent bloqués.
    expect(scene.pending()).toBeNull();
    expect(scene.busy()).toBe(true);
    expect(scene.ready()).toBe(false);

    ros.emit('/real_table/control_state', state(false, true, 'Cube et bac repositionnés.'));
    expect(scene.ready()).toBe(true);
  });

  it('affiche le refus du contrôleur', () => {
    ros.emit('/real_table/control_state', state(false, true, 'Prêt.'));

    scene.request('pick');
    ros.serviceCalls[0].respond({ success: false, message: 'Un mouvement est déjà en cours. Attendre sa fin.' });

    expect(scene.notice()).toBe('Un mouvement est déjà en cours. Attendre sa fin.');
    expect(scene.busy()).toBe(false);
  });

  it("signale un appel qui échoue côté rosbridge", () => {
    ros.emit('/real_table/control_state', state(false, true, 'Prêt.'));

    scene.request('randomize');
    ros.serviceCalls[0].fail('Service /real_table/randomize does not exist');

    expect(scene.notice()).toContain('Simulation indisponible');
    expect(scene.notice()).toContain('does not exist');
    expect(scene.pending()).toBeNull();
  });

  it('tient un journal des phrases d\'état, sans répéter celles du battement de chaque seconde', () => {
    ros.emit('/real_table/control_state', state(true, false, 'Recherche de deux positions accessibles…'));
    ros.emit('/real_table/control_state', state(true, false, 'Recherche de deux positions accessibles…'));
    ros.emit('/real_table/control_state', state(false, false, 'Échec : Aucune paire de positions accessible trouvée'));

    expect(scene.history().map(({ text, level }) => ({ text, level }))).toEqual([
      { text: 'Échec : Aucune paire de positions accessible trouvée', level: 'error' },
      { text: 'Recherche de deux positions accessibles…', level: 'info' },
    ]);
  });

  it('considère le contrôleur arrêté après 10 s sans état', () => {
    vi.useFakeTimers();
    ros.emit('/real_table/control_state', state(false, true, 'Prêt.'));
    expect(scene.live()).toBe(true);

    vi.advanceTimersByTime(9_000);
    expect(scene.live()).toBe(true);

    vi.advanceTimersByTime(1_500);
    expect(scene.live()).toBe(false);
    expect(scene.ready()).toBe(false);
  });

  it('ignore un état illisible', () => {
    expect(parseSceneState('pas du json')).toBeNull();
    expect(parseSceneState('{"busy": "oui", "can_pick": true, "message": "x"}')).toBeNull();
    expect(parseSceneState('{"busy": false, "can_pick": true, "message": "x"}')?.bin).toBeNull();
  });
});
