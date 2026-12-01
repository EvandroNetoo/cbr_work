# Comandos principais

## Atualização — notebook

Aplicar alterações de IP nas placas.
```bash
bash ~/ros2_ws/src/cbr_work/configure_robot_network.bash
```

Enviar o código às placas.
```bash
bash ~/ros2_ws/src/cbr_work/deploy_robot.sh
```

## Iniciar

Banana — iniciar hardware e sensores.
```bash
systemctl --user start cbr-banana.service
```

Raspberry — iniciar processamento e bridge.
```bash
systemctl --user start cbr-rasp.service cbr-zenoh.service
```

Notebook — iniciar a bridge.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash bridge-notebook
```

Notebook — abrir RViz com controle Xbox.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash rviz enable_xbox_teleop:=true
```

Abrir rviz com movit wsl (se abrir o movit em dois pc pode dar bo)
'''
ros2 launch bringup telemetry.launch.py
'''

## Missão — notebook

Executar a missão; Ctrl+C desconecta o cliente sem cancelar a missão aceita.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash mission 7_final_test
ros2 action send_goal /mission/execute   interfaces/action/ExecuteMission   "{plan_id: 7_final_test, start_pose: start}"   --feedback
```

Consultar o estado da missão.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash status
```

Cancelar a missão, substituindo UUID pelo identificador recebido.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash cancel UUID
```

Consultar o resultado pelo UUID.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash result UUID
```

## Comandos ROS diretos — notebook

Carregar o ambiente neste terminal.
```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ros2_ws/src/cbr_work/bringup/scripts/dds_environment.bash notebook
```

## Testes individuais

Limpar os costmaps local e global com a navegação em execução.
```bash
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap "{}"
```

Executar o controle de distância à parede por até 20 segundos.
```bash
ros2 action send_goal /vl53/follow_wall interfaces/action/FollowWall \
  "{wall_distance_mm: 10, travel_distance_mm: 0, wall_tolerance_mm: 5, \
  travel_tolerance_mm: 5, max_alignment_error_mm: 0, \
  alignment_error_ignore_duration: {sec: 0, nanosec: 0}, \
  alignment_recovery_distance_mm: 0, minimum_lateral_clearance_mm: 100, \
  timeout: {sec: 20, nanosec: 0}}" --feedback
```

Analisar a cena durante dois segundos com o detector 1.
```bash
ros2 action send_goal /vision/analyze_scene interfaces/action/AnalyzeScene "{requested_detectors: 1, duration: {sec: 2, nanosec: 0}, work_surface_height_m: 0.0}" --feedback
```

Analisar a cena com o detector 4 e a região de busca indicada.
```bash
ros2 action send_goal /vision/analyze_scene interfaces/action/AnalyzeScene \
  "{requested_detectors: 4, duration: {sec: 2, nanosec: 0}, work_surface_height_m: 0.0, table_search_x_min_m: -0.27, table_search_x_max_m: 0.27, table_search_y_min_m: -0.35, table_search_y_max_m: -0.03, table_grid_resolution_m: 0.01}" --feedback
```

Ativar a captura da câmera.
```bash
ros2 service call /camera/set_capture std_srvs/srv/SetBool "{data: true}"
```

Acender o LED de visão da base.
```bash
ros2 service call /base_hardware/set_vision_led std_srvs/srv/SetBool "{data: true}"
```

### Manipulador

Preparar para navegação com a garra vazia.
```bash
ros2 action send_goal /manipulation/prepare interfaces/action/PrepareManipulator \
  "{mode: 1, gripper_loaded: false}" --feedback
```

Coletar pela AprilTag 5 usando o perfil tabletop.
```bash
ros2 action send_goal /manipulation/pick interfaces/action/PickObject \
  "{tag_id: 5, profile: tabletop, ws_height_cm: 10}" --feedback
```

Armazenar no compartimento interno; slot_id aceita left ou right.
```bash
ros2 action send_goal /manipulation/store interfaces/action/StoreObject \
  "{slot_id: left}" --feedback
```

Retirar do compartimento interno; slot_id aceita left ou right.
```bash
ros2 action send_goal /manipulation/retrieve interfaces/action/RetrieveObject \
  "{slot_id: left}" --feedback
```

Colocar o objeto na pose explícita do TCP, em metros.
```bash
ros2 action send_goal /manipulation/place_at_pose interfaces/action/PlaceAtPose \
  "{release_pose: {header: {frame_id: arm_base_link}, pose: \
  {position: {x: 0.20, y: 0.0, z: 0.10}, orientation: {w: 1.0}}}}" --feedback
```

Colocar sobre a mesa, com altura da superfície em centímetros.
```bash
ros2 action send_goal /manipulation/place_on_table interfaces/action/PlaceOnTable \
  "{ws_height_cm: 10.0}" --feedback
```

Para testar o recorte pelas paredes laterais, informe as distâncias em metros
medidas a partir do centro do robô. Exemplo com parede esquerda a 0,25 m e
direita a 0,40 m (substitua pelas distâncias reais):
```bash
ros2 action send_goal /manipulation/place_on_table interfaces/action/PlaceOnTable \
  "{ws_height_cm: 10.0, left_wall_distance_m: 0.25, right_wall_distance_m: 0.40}" --feedback
```

Colocar no container; container_color aceita 1 vermelho ou 2 azul.
```bash
ros2 action send_goal /manipulation/place_in_container interfaces/action/PlaceInContainer \
  "{ws_height_cm: 8.0, container_color: 2}" --feedback
```

Empilhar sobre o objeto identificado pela AprilTag 5.
```bash
ros2 action send_goal /manipulation/stack interfaces/action/StackObject \
  "{support_tag_id: 5, ws_height_cm: 10.0}" --feedback
```

Depositar na mesa de precisão com a tag 4 e os offsets previamente calibrados.
```bash
ros2 action send_goal /manipulation/place_on_precision_table interfaces/action/PlaceOnPrecisionTable "{reference_tag_id: 101, ws_height_cm: 10.0, require_alignment: false, apriltag_max_depth_m: 1.0, use_front_place: true}" --feedback
```

Corrigir o cubo 7 inclinado na mesa de precisão, com análise própria.
```bash
ros2 action send_goal /manipulation/correct_precision_placement interfaces/action/CorrectPrecisionPlacement \
  "{tag_id: 7}" --feedback
```

Ajustar o limiar de inclinação em graus (padrão: 3.0; só empurra acima do limiar).
```bash
ros2 param set /manipulation_server precision_correction.tilt_threshold_deg 3.0
```

Colocar na prateleira fixa; a pose fictícia place_on_shelf_high no SRDF precisa ser calibrada antes do uso.
```bash
ros2 action send_goal /manipulation/place_on_shelf interfaces/action/PlaceOnShelf \
  "{}" --feedback
```

Desabilitar o torque do braço; sustentar o manipulador antes, pois ele pode ceder.
```bash
ros2 service call /so101_hardware_node/set_torque std_srvs/srv/SetBool "{data: false}"
```

## Diagnóstico

Notebook — diagnosticar a comunicação.
```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash diagnose notebook
```

Medir a frequência do LiDAR.
```bash
ros2 topic hz /scan_front
```

Consultar a transformação do mapa para a base.
```bash
ros2 run tf2_ros tf2_echo map base_footprint
```

Consultar se está tudo pronto
```bash
ros2 control list_controllers
ros2 lifecycle get /bt_navigator
ros2 action info /mission/execute
ros2 action info /vl53/follow_wall
```

Banana — consultar o serviço de hardware.
```bash
systemctl --user status cbr-banana.service --no-pager -l
```

Raspberry — consultar processamento e bridge.
```bash
systemctl --user status cbr-rasp.service cbr-zenoh.service --no-pager -l
```

Banana — acompanhar os logs dos nós do hardware (execução mais recente).
```bash
ROS_LOG_DIR=~/.ros/log/cbr-banana ros2 run bringup follow_logs
```

Raspberry — acompanhar os logs dos nós do processing (execução mais recente).
```bash
ROS_LOG_DIR=~/.ros/log/cbr-rasp ros2 run bringup follow_logs
```

Ctrl+C encerra somente a visualização. Após reiniciar o launch, execute novamente
para selecionar a nova execução. Os comandos acima exigem o ambiente ROS e o
overlay carregados.

Banana — acompanhar as mensagens do serviço e do launch.
```bash
journalctl --user -u cbr-banana.service -n 100 -f
sudo journalctl _SYSTEMD_USER_UNIT=cbr-banana.service -f -n 100
```

Raspberry — acompanhar as mensagens dos serviços e do launch.
```bash
journalctl --user -u cbr-rasp.service -u cbr-zenoh.service -n 100 -f
```

## Plano e painel de testes — notebook

Gerar o plano da prova.
```bash
ros2 run mission_manager generate_plan \
  --task ~/Downloads/FINAL_seed10_equipe.yaml \
  --objective visits_then_distance \
  --output ~/ros2_ws/src/cbr_work/mission_manager/config/plans/final_otimizado.yaml --force
```

Abrir o painel de testes.
```bash
bash ~/ros2_ws/src/cbr_work/tools/robot_test_dashboard/run.sh
```

## Desligar

Raspberry — parar processamento e bridge.
```bash
systemctl --user stop cbr-rasp.service cbr-zenoh.service
```

Banana — parar hardware e sensores.
```bash
systemctl --user stop cbr-banana.service
```

## Recarregar configuração Zenoh

Raspberry — reiniciar somente a bridge.
```bash
systemctl --user restart cbr-zenoh.service
```

## Recuperar MoveIt quando Plan ou Plan and Execute travar

Este procedimento recupera o funcionamento após a queda do `move_group`; não é
uma correção definitiva da causa. Não precisa desligar o robô nem reiniciar a Banana.

1. Feche todos os RViz, inclusive em outro computador ou no WSL.

2. Notebook — encerre a bridge antiga com Ctrl+C no terminal que executa
   `bridge-notebook`. Se não encontrar esse terminal, use:

   ```bash
   pkill -INT -f '(^|/)zenoh-bridge-ros2dds([[:space:]]|$)'
   ```

3. Raspberry — reinicie o processamento e aguarde cerca de 45 segundos:

   ```bash
   systemctl --user restart cbr-rasp.service
   ```

4. Notebook — inicie uma nova bridge e deixe este terminal aberto:

   ```bash
   bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash bridge-notebook
   ```

5. Notebook — em outro terminal, abra somente um RViz com a configuração do MoveIt:

   ```bash
   bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash rviz
   ```

6. Teste primeiro **Plan**. Depois teste **Plan and Execute**, com o espaço do braço livre.
