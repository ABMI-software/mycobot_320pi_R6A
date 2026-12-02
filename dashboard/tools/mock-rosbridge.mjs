// Faux rosbridge pour développer sans ROS ni robot : `npm run mock:ros`, puis `npm start`.
// Il implémente juste ce qu'il faut du protocole rosbridge (advertise, publish, subscribe, call_service) :
// - /to_robot → réponse sur /from_robot, comme bridge_pi_simple.py sur la Pi ;
// - /real_table/* → scène Gazebo factice, comme sim_scene_control.py (état chaque seconde, randomize, pick).
import { WebSocketServer } from 'ws';

/** Port 9090 comme rosbridge. Autre port : MOCK_ROS_PORT=9091, puis ouvrir l'interface avec ?ros=ws://localhost:9091. */
const PORT = Number(process.env.MOCK_ROS_PORT ?? 9090);
const SCENE_STATE = '/real_table/control_state';
const server = new WebSocketServer({ port: PORT });

/** Une fonction par interface connectée, appelée à chaque changement de la scène. */
const sceneListeners = new Set();

server.on('connection', (socket) => {
  console.log('Interface connectée');
  const subscriptions = new Set();
  const send = (message) => socket.send(JSON.stringify(message));

  const publishScene = () => {
    if (subscriptions.has(SCENE_STATE)) {
      send({ op: 'publish', topic: SCENE_STATE, msg: { data: JSON.stringify(scene) } });
    }
  };
  // Comme sim_scene_control : un état chaque seconde, et à chaque changement.
  const heartbeat = setInterval(publishScene, 1000);
  sceneListeners.add(publishScene);

  socket.on('message', (raw) => {
    const message = JSON.parse(raw.toString());
    switch (message.op) {
      case 'subscribe':
        subscriptions.add(message.topic);
        // Topic TRANSIENT_LOCAL côté ROS : le dernier état arrive dès l'abonnement.
        if (message.topic === SCENE_STATE) {
          publishScene();
        }
        break;
      case 'unsubscribe':
        subscriptions.delete(message.topic);
        break;
      case 'publish':
        if (message.topic === '/to_robot') {
          console.log('/to_robot   ←', message.msg.data);
          const reply = fakePiReply(message.msg.data);
          console.log('/from_robot →', reply);
          if (subscriptions.has('/from_robot')) {
            send({ op: 'publish', topic: '/from_robot', msg: { data: reply } });
          }
        }
        break;
      case 'call_service':
        send(fakeServiceCall(message));
        break;
    }
  });

  socket.on('close', () => {
    clearInterval(heartbeat);
    sceneListeners.delete(publishScene);
    console.log('Interface déconnectée');
  });
});

// -----------------------------------------------------------------------------
// Pi factice (bridge_pi_simple.py)
// -----------------------------------------------------------------------------

/** Pose simulée du bras, en degrés : home au démarrage, comme le vrai robot. */
const HOME = [0, 8, -127, 40, 0, 0];
let pose = [...HOME];
/** Position simulée de l'outil (mm puis degrés). Ne suit pas les angles : c'est un faux. */
let coords = [153.2, -64.1, 251.0, -179.9, 0.3, -90.0];

/** Écrit une liste comme Python l'afficherait : [0.0, 8.0, -127.5]. */
const pythonList = (values) => `[${values.map((v) => (Number.isInteger(v) ? v.toFixed(1) : String(v))).join(', ')}]`;

/** Mêmes réponses texte que bridge_pi_simple.py (méthode execute_json). */
function fakePiReply(data) {
  let command;
  try {
    command = JSON.parse(data);
  } catch {
    return 'ERROR: JSON invalide';
  }
  switch (command.action) {
    case 'send_angles':
      pose = [...command.angles];
      return `OK: angles envoyés [${command.angles.join(', ')}]`;
    case 'go_home':
      pose = [...HOME];
      return 'OK: retour home';
    case 'go_zero':
      pose = [0, 0, 0, 0, 0, 0];
      return 'OK: retour zero';
    case 'send_coords':
      coords = [...command.coords];
      return `OK: coords envoyées [${command.coords.slice(0, 3).join(', ')}]`;
    case 'get_angles':
      return `ANGLES: ${pythonList(pose)}`;
    case 'get_coords':
      return `COORDS: ${pythonList(coords)}`;
    case 'power_on':
      return 'OK: moteurs allumés';
    case 'power_off':
      return 'OK: moteurs relâchés';
    default:
      return `ERROR: action inconnue ${command.action}`;
  }
}

// -----------------------------------------------------------------------------
// Scène Gazebo factice (sim_scene_control.py)
// -----------------------------------------------------------------------------

/** Même JSON que sim_scene_control.publish_state. */
const scene = { busy: false, can_pick: true, message: 'Prêt. Randomiser ou lancer la prise.', bin_xy: [0.3, -0.12] };

function updateScene(changes) {
  Object.assign(scene, changes);
  console.log('scène       →', scene.message);
  sceneListeners.forEach((publish) => publish());
}

/** Joue une suite d'étapes [délai en ms, changements] après une demande acceptée. */
function play(steps) {
  let at = 0;
  for (const [delay, changes] of steps) {
    at += delay;
    setTimeout(() => updateScene(changes), at);
  }
}

const round3 = (value) => Math.round(value * 1000) / 1000;

/** Phrases du vrai contrôleur pour le randomize ; celles de la prise sont inventées. */
const STEPS = {
  randomize: () => [
    [1500, { message: 'Recherche de deux positions accessibles…' }],
    [1200, { message: 'Repositionnement du cube et du bac…' }],
    [
      1000,
      {
        busy: false,
        can_pick: true,
        bin_xy: [round3(0.2 + Math.random() * 0.12), round3(-0.18 + Math.random() * 0.36)],
        message: 'Cube et bac repositionnés. Cliquer sur « Lancer la prise ».',
      },
    ],
  ],
  pick: () => [
    [2000, { message: 'Approche du cube…' }],
    [2000, { message: 'Saisie du cube…' }],
    [2000, { message: 'Dépôt dans le bac…' }],
    [1500, { busy: false, message: 'red_cube : déposé dans le bac (simulation factice).' }],
  ],
};

const SERVICES = { '/real_table/randomize': 'randomize', '/real_table/pick': 'pick' };

/** Réponse rosbridge à un call_service, avec la logique de sim_scene_control.request_action. */
function fakeServiceCall({ id, service }) {
  const reply = (values, result = true) => ({ op: 'service_response', id, service, values, result });
  const action = SERVICES[service];
  console.log('service     ←', service);
  if (!action) {
    return reply(`Service ${service} does not exist`, false);
  }
  if (scene.busy) {
    return reply({ success: false, message: 'Un mouvement est déjà en cours. Attendre sa fin.' });
  }
  if (action === 'pick' && !scene.can_pick) {
    return reply({ success: false, message: 'Randomiser la scène avant une nouvelle prise.' });
  }
  const message = action === 'randomize' ? 'Préparation des nouvelles positions…' : 'Localisation et prise du cube…';
  updateScene({ busy: true, can_pick: false, message });
  play(STEPS[action]());
  return reply({ success: true, message });
}

console.log(`Faux rosbridge à l'écoute sur ws://localhost:${PORT} (Ctrl+C pour arrêter)`);
