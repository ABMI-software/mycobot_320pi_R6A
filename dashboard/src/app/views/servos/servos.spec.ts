import { ComponentFixture, TestBed } from '@angular/core/testing';
import { provideRouter } from '@angular/router';
import { RosClient } from '../../core/ros/ros-client';
import { FakeRosClient } from '../../core/ros/testing/fake-ros-client';
import { Servos } from './servos';

describe('Servos', () => {
  let ros: FakeRosClient;
  let fixture: ComponentFixture<Servos>;
  let page: HTMLElement;

  beforeEach(async () => {
    ros = new FakeRosClient();
    TestBed.configureTestingModule({
      imports: [Servos],
      providers: [{ provide: RosClient, useValue: ros }, provideRouter([])],
    });
    fixture = TestBed.createComponent(Servos);
    page = fixture.nativeElement;
    await fixture.whenStable();
  });

  afterEach(() => vi.useRealTimers());

  function button(label: string): HTMLButtonElement {
    const found = Array.from(page.querySelectorAll('button')).find((b) => b.textContent?.includes(label));
    if (!found) throw new Error(`Bouton « ${label} » introuvable`);
    return found;
  }

  /** Actions envoyées sur /to_robot, dans l'ordre. */
  const actions = () => ros.published.map((p) => JSON.parse((p.message as { data: string }).data).action);

  /** Simule une réponse de la Pi, puis laisse la vue se mettre à jour. */
  async function piReplies(text: string): Promise<void> {
    ros.emit('/from_robot', { data: text });
    await fixture.whenStable();
  }

  it("sonde la Pi à l'ouverture et n'active ON / OFF qu'une fois qu'elle a répondu", async () => {
    expect(actions()).toEqual(['get_angles']);
    expect(button('ON').disabled).toBe(true);
    expect(button('OFF').disabled).toBe(true);

    await piReplies('ANGLES: [0.0, 8.0, -127.0, 40.0, 0.0, 0.0]');

    expect(page.textContent).toContain('Répond');
    expect(page.textContent).toContain('-127.0°');
    expect(button('ON').disabled).toBe(false);
    expect(button('OFF').disabled).toBe(false);
  });

  it("fixe les servos avec power_on et l'affiche après l'accusé de la Pi", async () => {
    await piReplies('ANGLES: [0.0, 8.0, -127.0, 40.0, 0.0, 0.0]');

    button('ON').click();
    await fixture.whenStable();
    expect(actions().at(-1)).toBe('power_on');
    expect(page.textContent).toContain('État inconnu');

    await piReplies('OK: moteurs allumés');

    expect(page.textContent).toContain('Fixés');
    // Relecture de la pose après l'ordre.
    expect(actions().at(-1)).toBe('get_angles');
  });

  it("demande confirmation avant de relâcher, et n'envoie rien si on annule", async () => {
    await piReplies('ANGLES: [0.0, 8.0, -127.0, 40.0, 0.0, 0.0]');

    button('OFF').click();
    await fixture.whenStable();

    expect(page.querySelector('[role="alertdialog"]')?.textContent).toContain('Tenez le bras');
    expect(document.activeElement?.textContent).toContain('Annuler');
    expect(actions()).not.toContain('power_off');

    button('Annuler').click();
    await fixture.whenStable();

    expect(page.querySelector('[role="alertdialog"]')).toBeNull();
    expect(actions()).not.toContain('power_off');
  });

  it('relâche les servos avec power_off une fois confirmé', async () => {
    await piReplies('ANGLES: [0.0, 8.0, -127.0, 40.0, 0.0, 0.0]');

    button('OFF').click();
    await fixture.whenStable();
    button('Relâcher maintenant').click();
    await fixture.whenStable();

    expect(actions().at(-1)).toBe('power_off');

    await piReplies('OK: moteurs relâchés');

    expect(page.textContent).toContain('Relâchés');
  });

  it("affiche l'erreur renvoyée par la Pi", async () => {
    await piReplies('ANGLES: [0.0, 8.0, -127.0, 40.0, 0.0, 0.0]');

    button('ON').click();
    await piReplies('ERROR: Robot non connecté');

    expect(page.querySelector('[role="alert"]')?.textContent).toContain('Robot non connecté');
    expect(page.textContent).toContain('État inconnu');
  });

  it('resonde une Pi muette toutes les 5 s', async () => {
    vi.useFakeTimers();
    fixture.destroy();
    ros.published.length = 0;
    fixture = TestBed.createComponent(Servos);
    page = fixture.nativeElement;
    fixture.detectChanges();
    expect(actions()).toEqual(['get_angles']);

    await vi.advanceTimersByTimeAsync(3_000);
    fixture.detectChanges();
    expect(page.textContent).toContain('Muette');

    await vi.advanceTimersByTimeAsync(5_000);
    expect(actions()).toEqual(['get_angles', 'get_angles']);
  });
});
