import { ComponentFixture, TestBed } from '@angular/core/testing';
import { RosClient } from '../../core/ros/ros-client';
import { FakeRosClient } from '../../core/ros/testing/fake-ros-client';
import { JointControl } from './joint-control';

describe('JointControl', () => {
  let ros: FakeRosClient;
  let fixture: ComponentFixture<JointControl>;
  let page: HTMLElement;

  beforeEach(async () => {
    ros = new FakeRosClient();
    TestBed.configureTestingModule({
      imports: [JointControl],
      providers: [{ provide: RosClient, useValue: ros }],
    });
    fixture = TestBed.createComponent(JointControl);
    page = fixture.nativeElement;
    await fixture.whenStable();
  });

  /** Saisit une valeur dans le champ numérique d'un axe, comme un utilisateur. */
  function typeAngle(joint: string, degrees: number): void {
    const field = page.querySelector<HTMLInputElement>(`input[aria-label="${joint}, valeur en degrés"]`)!;
    field.value = String(degrees);
    field.dispatchEvent(new Event('change'));
  }

  function button(label: string): HTMLButtonElement {
    // includes et non === : le libellé peut être précédé d'une icône.
    const found = Array.from(page.querySelectorAll('button')).find((b) => b.textContent?.includes(label));
    if (!found) throw new Error(`Bouton « ${label} » introuvable`);
    return found;
  }

  /** Commande JSON envoyée en dernier sur /to_robot. */
  function lastCommand(): unknown {
    const last = ros.published.at(-1)!;
    expect(last.topic).toBe('/to_robot');
    return JSON.parse((last.message as { data: string }).data);
  }

  it('envoie au robot les angles saisis quand on clique sur « Envoyer les angles »', async () => {
    typeAngle('J1', 45);
    typeAngle('J3', -30);

    button('Envoyer les angles').click();
    await fixture.whenStable();

    expect(lastCommand()).toEqual({ action: 'send_angles', angles: [45, 0, -30, 0, 0, 0], speed: 20 });
  });

  it("affiche l'erreur et n'envoie rien si un angle dépasse la butée", async () => {
    typeAngle('J2', 500);

    button('Envoyer les angles').click();
    await fixture.whenStable();

    expect(ros.published).toEqual([]);
    expect(page.querySelector('[role="alert"]')?.textContent).toContain('J2');
  });

  it("signale les axes modifiés jusqu'au prochain envoi", async () => {
    typeAngle('J1', 45);
    page.querySelector<HTMLButtonElement>('[aria-label="Augmenter J2"]')!.click();
    await fixture.whenStable();

    expect(page.querySelector('.pending')?.textContent).toContain('2 axes modifiés');

    button('Envoyer les angles').click();
    await fixture.whenStable();

    expect(lastCommand()).toEqual({ action: 'send_angles', angles: [45, 1, 0, 0, 0, 0], speed: 20 });
    expect(page.querySelector('.pending')).toBeNull();
  });

  it('envoie directement les six axes à 0° avec « Tout à 0° »', async () => {
    typeAngle('J1', 45);
    page.querySelector<HTMLInputElement>('#speed')!.value = '50';
    page.querySelector<HTMLInputElement>('#speed')!.dispatchEvent(new Event('input'));

    button('Tout à 0°').click();
    await fixture.whenStable();

    expect(lastCommand()).toEqual({ action: 'send_angles', angles: [0, 0, 0, 0, 0, 0], speed: 50 });
    expect(page.querySelector('.pending')).toBeNull();
  });

  it('place les curseurs sur la pose réelle lue sur le robot', async () => {
    button('Lire la pose actuelle').click();
    expect(lastCommand()).toEqual({ action: 'get_angles' });

    ros.emit('/from_robot', { data: 'ANGLES: [12.46, 8.0, -127.0, 40.0, 0.0, 0.0]' });
    await fixture.whenStable();

    const value = (joint: string) =>
      page.querySelector<HTMLInputElement>(`input[aria-label="${joint}, valeur en degrés"]`)!.value;
    expect([value('J1'), value('J3')]).toEqual(['12.5', '-127']);
    expect(page.querySelector('.sync')?.textContent).toContain('Curseurs alignés');
    // La pose lue devient la référence : aucun axe n'est « modifié ».
    expect(page.querySelector('.pending')).toBeNull();
  });

  describe("onglet « Position de l'outil »", () => {
    const value = (axis: string) =>
      page.querySelector<HTMLInputElement>(`input[aria-label="${axis}, valeur en millimètres"]`)?.value ??
      page.querySelector<HTMLInputElement>(`input[aria-label="${axis}, valeur en degrés"]`)!.value;

    /** Ouvre l'onglet et remplit les champs avec une position lue sur le robot. */
    async function openWithReading(): Promise<void> {
      button("Position de l'outil").click();
      await fixture.whenStable();
      button('Lire la position actuelle').click();
      expect(lastCommand()).toEqual({ action: 'get_coords' });
      ros.emit('/from_robot', { data: 'COORDS: [153.24, -64.1, 251.0, -179.9, 0.3, -90.0]' });
      await fixture.whenStable();
    }

    function typeCoord(axis: string, amount: number): void {
      const field =
        page.querySelector<HTMLInputElement>(`input[aria-label="${axis}, valeur en millimètres"]`) ??
        page.querySelector<HTMLInputElement>(`input[aria-label="${axis}, valeur en degrés"]`)!;
      field.value = String(amount);
      field.dispatchEvent(new Event('change'));
    }

    it("n'autorise l'envoi qu'après une première lecture de la position", async () => {
      button("Position de l'outil").click();
      await fixture.whenStable();

      expect(button('Envoyer la position').disabled).toBe(true);
      expect(page.querySelector('input[aria-label="X, valeur en millimètres"]')).toBeNull();
    });

    it('remplit les champs avec la position lue sur le robot', async () => {
      await openWithReading();

      expect([value('X'), value('Z'), value('RX')]).toEqual(['153.2', '251', '-179.9']);
      expect(page.querySelector('.sync')?.textContent).toContain("Champs alignés sur la position réelle de l'outil");
      expect(page.querySelector('.pending')).toBeNull();
    });

    it('envoie la position modifiée, en trajectoire linéaire par défaut puis angulaire', async () => {
      await openWithReading();
      typeCoord('Z', 200);
      await fixture.whenStable();
      expect(page.querySelector('.pending')?.textContent).toContain('1 axe modifié');

      button('Envoyer la position').click();
      await fixture.whenStable();
      expect(lastCommand()).toEqual({
        action: 'send_coords',
        coords: [153.2, -64.1, 200, -179.9, 0.3, -90],
        speed: 20,
        mode: 1,
      });
      expect(page.querySelector('.pending')).toBeNull();

      button('Angulaire').click();
      button('Envoyer la position').click();
      expect(lastCommand()).toMatchObject({ action: 'send_coords', mode: 0 });
    });

    it("affiche l'erreur et n'envoie rien si une coordonnée sort des limites", async () => {
      await openWithReading();
      const before = ros.published.length;
      typeCoord('Z', 600);

      button('Envoyer la position').click();
      await fixture.whenStable();

      expect(ros.published.length).toBe(before);
      expect(page.querySelector('[role="alert"]')?.textContent).toContain('Z : 600 mm hors limites');
    });

    it("garde les angles réglés quand on change d'onglet", async () => {
      typeAngle('J1', 45);
      button("Position de l'outil").click();
      await fixture.whenStable();
      button('Angles des axes').click();
      await fixture.whenStable();

      expect(page.querySelector<HTMLInputElement>('input[aria-label="J1, valeur en degrés"]')!.value).toBe('45');
    });
  });

  it('désactive les commandes quand rosbridge est déconnecté', async () => {
    ros.status.set('disconnected');
    await fixture.whenStable();

    expect(button('Envoyer les angles').disabled).toBe(true);
    expect(button('Position home').disabled).toBe(true);
    expect(button('Tout à 0°').disabled).toBe(true);
    expect(button('Lire la pose actuelle').disabled).toBe(true);
  });
});
