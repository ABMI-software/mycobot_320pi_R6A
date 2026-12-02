/**
 * Interface ROS du nœud sim_scene_control (mycobot_gateway), lancé par real_table.launch.py :
 * la scène Gazebo « cube et bac rouges », réplique du banc réel.
 */
export const SIM_SCENE = {
  /** État JSON { busy, can_pick, message, bin_xy }, publié chaque seconde et à chaque changement. */
  state: { name: '/real_table/control_state', type: 'std_msgs/msg/String' },
  /** Nouvelles positions du cube et du bac, tirées dans la zone accessible du bras. */
  randomize: { name: '/real_table/randomize', type: 'std_srvs/srv/Trigger' },
  /** Prise du cube guidée par les caméras simulées, puis dépôt dans le bac. */
  pick: { name: '/real_table/pick', type: 'std_srvs/srv/Trigger' },
  /** Sans état depuis ce délai, le contrôleur est considéré comme arrêté (même seuil que sim_scene_panel.py). */
  staleAfterMs: 10_000,
  /** Le service répond dès qu'il a accepté ou refusé la demande : le mouvement se suit ensuite par l'état. */
  callTimeoutMs: 5_000,
  /** demo:=false : pas de prise automatique au lancement ; panel:=false : pas de panneau Tkinter en double. */
  launch: 'ros2 launch mycobot_gateway real_table.launch.py demo:=false panel:=false',
} as const;
