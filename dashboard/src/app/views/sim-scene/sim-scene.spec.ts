import { ComponentFixture, TestBed } from '@angular/core/testing';
import { RosClient } from '../../core/ros/ros-client';
import { FakeRosClient } from '../../core/ros/testing/fake-ros-client';
import { SimScene } from './sim-scene';

describe('SimScene', () => {
  let ros: FakeRosClient;
  let fixture: ComponentFixture<SimScene>;
  let page: HTMLElement;

  beforeEach(async () => {
    ros = new FakeRosClient();
    TestBed.configureTestingModule({
      imports: [SimScene],
      providers: [{ provide: RosClient, useValue: ros }],
    });
    fixture = TestBed.createComponent(SimScene);
    page = fixture.nativeElement;
    await fixture.whenStable();
  });

  function button(label: string): HTMLButtonElement {
    const found = Array.from(page.querySelectorAll('button')).find((b) => b.textContent?.includes(label));
    if (!found) throw new Error(`Bouton « ${label} » introuvable`);
    return found;
  }

  /** Simule un état publié par sim_scene_control, puis laisse la vue se mettre à jour. */
  async function controllerPublishes(busy: boolean, canPick: boolean, message: string): Promise<void> {
    ros.emit('/real_table/control_state', {
      data: JSON.stringify({ busy, can_pick: canPick, message, bin_xy: [0.312, -0.118] }),
    });
    await fixture.whenStable();
  }

  it('attend la simulation et indique comment la lancer', () => {
    expect(page.textContent).toContain('En attente de la simulation');
    expect(page.textContent).toContain('real_table.launch.py');
    expect(button('Randomiser').disabled).toBe(true);
    expect(button('Lancer la prise').disabled).toBe(true);
  });

  it("affiche l'état du contrôleur et la position du bac", async () => {
    await controllerPublishes(false, true, 'Prêt. Randomiser ou lancer la prise.');

    expect(page.querySelector('[role="status"]')?.textContent).toContain('Prêt. Randomiser ou lancer la prise.');
    expect(page.textContent).toContain('x 0.312 m · y -0.118 m');
    expect(page.textContent).not.toContain('real_table.launch.py');
    expect(button('Randomiser').disabled).toBe(false);
    expect(button('Lancer la prise').disabled).toBe(false);
  });

  it('randomise la scène et bloque les commandes pendant le mouvement', async () => {
    await controllerPublishes(false, true, 'Prêt.');

    button('Randomiser').click();
    await fixture.whenStable();

    expect(ros.serviceCalls.map((call) => call.service)).toEqual(['/real_table/randomize']);
    expect(page.textContent).toContain('Demande envoyée');

    ros.serviceCalls[0].respond({ success: true, message: 'Préparation des nouvelles positions…' });
    await controllerPublishes(true, false, 'Recherche de deux positions accessibles…');

    expect(page.textContent).toContain('Mouvement en cours');
    expect(button('Randomiser').disabled).toBe(true);
    expect(button('Lancer la prise').disabled).toBe(true);
  });

  it('demande de randomiser avant une nouvelle prise', async () => {
    await controllerPublishes(false, false, 'red_cube : déposé dans le bac.');

    expect(button('Randomiser').disabled).toBe(false);
    expect(button('Lancer la prise').disabled).toBe(true);
    expect(page.textContent).toContain('randomisez-la avant une nouvelle prise');
  });

  it('affiche le refus du contrôleur', async () => {
    await controllerPublishes(false, true, 'Prêt.');

    button('Lancer la prise').click();
    ros.serviceCalls[0].respond({ success: false, message: 'Un mouvement est déjà en cours. Attendre sa fin.' });
    await fixture.whenStable();

    expect(page.querySelector('[role="alert"]')?.textContent).toContain('Un mouvement est déjà en cours');
  });
});
