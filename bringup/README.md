# bringup

O bringup oferece dois perfis distribuídos e mantém `robot.launch.py`
inalterado como rollback monolítico.

Na Banana Pi, `hardware.launch.py` inicia apenas drivers físicos e controle de
baixo nível: braço, base, LiDAR, IMU, VL53, um único `controller_manager`,
`joint_state_broadcaster` e os controllers. Na Raspberry Pi 4,
`processing.launch.py` inicia `robot_state_publisher`, EKF e, por padrão,
visão, localização/Nav2, MoveIt, manipulação e missão. RViz e teleop continuam
separados no perfil de workstation.

```bash
# Banana Pi
source "$(ros2 pkg prefix --share bringup)/scripts/dds_environment.bash" banana
ros2 launch bringup hardware.launch.py port:=/dev/ttyUSB0

# Raspberry Pi
source "$(ros2 pkg prefix --share bringup)/scripts/dds_environment.bash" rasp
ros2 launch bringup processing.launch.py
```

O mapa padrão é `arena`. A troca usa somente o nome instalado:

```bash
ros2 launch bringup processing.launch.py map:=arena_nova3
```

## Zonas proibidas do Nav2

`processing.launch.py map:=arena` carrega `maps/arena_keepout.yaml`; com
`map:=arena2`, carrega `maps/arena2_keepout.yaml`. As máscaras iniciais estão
totalmente livres, portanto ainda não bloqueiam nenhum trecho da arena.
O launch de navegação isolado usa `arena_keepout.yaml` por padrão; para outro
mapa, passe `keepout_mask:=` com o caminho do YAML instalado correspondente.
Se o mapa escolhido não tiver máscara, o perfil de processamento encerra com
um erro explícito antes de iniciar a navegação.

Para desenhar as paredes virtuais, edite o PGM `_keepout.pgm` correspondente
sem alterar suas dimensões nem a geometria do YAML. No modo `scale`,
branco (255) é livre, preto (0) é proibido e cinza representa custo
intermediário. A imagem deve manter
150 × 150 pixels, resolução de 0,05 m/célula, origem `[-0.611, -0.555, 0]`
e orientação zero. Se criar outro mapa, crie também `<nome>_keepout.pgm` e
`<nome>_keepout.yaml` com dimensões, resolução e origem alinhadas a ele.
`setup.py` já instala os arquivos PGM e YAML da pasta `maps`.

O `KeepoutFilter` está ativo no costmap global (planejamento) e no local
(controle). As máscaras usam `mode: scale` do MapServer: preto é proibido,
branco é livre e tons de cinza são custos intermediários. Na máscara
`arena2_keepout.pgm`, a faixa preta cobre até 0,25 m das marcações originais
e os tons de cinza diminuem o custo até 0,50 m. Para alterar a margem, edite
os pixels diretamente no PGM; não há geração de máscara no launch. A
`inflation_layer` comum, em `plugins`, permanece em 0,25 m para paredes e
obstáculos. A footprint atual mede 0,238 × 0,310 m, mais 0,02 m de
`footprint_padding`; confira a margem, a incerteza de localização e os
caminhos no RViz antes de testar com o robô em movimento.

Após editar a máscara, reconstrua e reinicie o bringup:

```bash
colcon build --symlink-install --packages-select bringup
source install/setup.bash
ros2 launch bringup processing.launch.py map:=arena
```

No RViz, sobreponha `/keepout_filter_mask`, `/global_costmap/costmap` e
`/local_costmap/costmap`. Os tópicos `/keepout_costmap_filter_info` e
`/keepout_filter_mask` devem estar disponíveis. Um goal dentro da região
proibida deve falhar; um goal além dela deve gerar um caminho ao redor.

Sem argumentos, todos os componentes de processamento ficam ativos. Para
retirar somente alguns deles, use `disable_components`:

```bash
# Raspberry Pi: tudo, menos a missão
ros2 launch bringup processing.launch.py disable_components:=mission
```

A seleção de componentes serve ao diagnóstico local nas placas. Na arquitetura
isolada, missão, visão, planejamento e demais componentes de autonomia ficam
nas placas; não inicie `processing.launch.py` no notebook. O padrão `all` do
Raspberry inclui toda a autonomia. O notebook executa apenas bridge e clientes.

`moveit` inicia o `move_group` depois que os controllers remotos do braço
respondem como ativos. `manipulation` inicia separadamente o servidor
semântico, permitindo que os dois componentes sejam distribuídos entre máquinas
diferentes.

O perfil distribuído usa câmera a 15 FPS, detector AprilTag limitado a 10 Hz e
`controller_manager` a 30 Hz. O braço amostra o setpoint mais recente a 60 Hz,
mas só escreve na serial quando ele muda; a taxa maior evita alias com o loop
de controle. A base mantém somente o comando mais recente e reenvia o alvo
estacionário a 5 Hz. O LiDAR permanece ativo no perfil de hardware; MoveIt pode
ser retirado com `disable_components:=moveit`.

As poses cartesianas e as detecções usadas pela manipulação são expressas em
`arm_base_link`. No perfil composto, `base_link` pertence ao chassi e difere da
base do braço pelo yaw físico de 90 graus do suporte.

O servidor `manipulation_server` e o MoveIt podem ser selecionados
independentemente. O gerenciador de missão também pode ser desligado sem afetar
os demais componentes; o notebook não é requisito para a autonomia.

No notebook, a workstation consome os tópicos publicados pelo robô sem iniciar
drivers, controllers ou outro `robot_state_publisher`:

```bash
source "$(ros2 pkg prefix --share bringup)/scripts/dds_environment.bash" notebook
ros2 launch bringup workstation.launch.py
```

O RViz inclui modelo, LiDAR, odometria, câmera, MotionPlanning e painéis
preparados para Nav2. Para diagnóstico, o perfil leve de navegação também pode
ser iniciado isoladamente depois do map server/AMCL e da pose inicial:

```bash
ros2 launch bringup navigation.launch.py
```

O launch encontra o YAML e a árvore BT no `share/bringup`; nenhum caminho do
workspace fica gravado nos parâmetros. Para diagnóstico ainda é possível
sobrescrever `params_file`, mas isso não é necessário no uso normal. O launch
legado `telemetry.launch.py` continua disponível para abrir apenas o mesmo
painel RViz.

No Xbox, `RB` habilita o movimento, `LB` ativa turbo, o stick esquerdo comanda
X/Y, o stick direito comanda yaw e `B` publica parada e solicita cancelamento
dos goals Nav2. Soltar `RB` ou perder a conexão também publica parada.

Os drivers físicos podem levar cerca de 20 segundos para conectar na Banana
Pi. O launch aguarda até 45 segundos pelos estados completos das seis juntas
comandadas do braço, das quatro rodas e da IMU antes de iniciar os controllers.
A saída de qualquer driver encerra o perfil de hardware.

```bash
ros2 launch bringup hardware.launch.py \
  port:=/dev/ttyUSB0 \
  hardware_state_timeout:=60.0
```

Para liberar as juntas do braço para posicionamento manual a qualquer momento,
mantendo os estados publicados pelo robô composto:

```bash
ros2 service call /so101_hardware_node/set_torque std_srvs/srv/SetBool \
  "{data: false}"
```

Nesse modo os comandos do braço são ignorados. Sustente-o antes da chamada,
pois as juntas podem cair sob o próprio peso. Use `"{data: true}"` no mesmo
serviço para reativar o torque sem reiniciar o robô.

Para alterar as taxas de câmera e controle no perfil distribuído:

```bash
ros2 launch bringup hardware.launch.py \
  port:=/dev/ttyUSB0 \
  controller_update_rate:=50 \
  base_deduplicate_commands:=false

ros2 launch bringup processing.launch.py camera_framerate:=30.0
```

## Validação distribuída

Meça por 60 segundos em repouso e durante uso, ocultando threads no `htop`
(`H`) para comparar processos agregados em cada placa:

```bash
# Raspberry Pi
pidstat -durwt -p ALL 1 60
ros2 topic hz /camera/image_rect
ros2 topic hz /apriltags/detections_camera

# Banana Pi
pidstat -durwt -p ALL 1 60
ros2 topic hz /so101_hardware/raw_joint_states
ros2 topic hz /base_hardware/raw_joint_states
```

Os valores esperados são 14–16 Hz para a imagem, 9–11 Hz para o detector e
28–32 Hz para os dois estados de hardware. Compare os dois perfis sob a mesma
temperatura/frequência de CPU. A meta é reduzir pelo menos 25% da CPU agregada
com visão e 30% em repouso, sem falhas seriais ou regressão de trajetória/parada.

Os argumentos de hardware pertencem ao braço e ao gate geral. A base não possui
configuração por CLI: hardware, geometria e controllers ficam nos YAMLs dos
pacotes `base_hardware`, `base_bringup` e `bringup`.

## Rede e operação

```text
Banana 10.50.0.1/30 ── eth0 / DDS domínio 10 ── Raspberry 10.50.0.2/30
                                                      │
                                                Zenoh TCP7447 / Wi-Fi
                                                      │
                                      Notebook / DDS 11 | WSL / DDS 12
```

As placas usam ROS 2 Jazzy, Cyclone DDS 0.10.5 e zenoh-bridge-ros2dds 1.10.2.
Os XML das placas permitem somente eth0, sem multicast e com peers Ethernet
fixos. O perfil notebook usa somente `lo` no domínio 11. O WSL usa SPDP na
interface espelhada e um domínio local separado, 12, para não redescobrir a
bridge do notebook nativo e criar loops; o runner seleciona esse perfil
automaticamente quando detecta WSL.
O cabo deve ter IPs estáticos /30, sem gateway; o Wi-Fi mantém SSH e Zenoh.
Não há failover DDS pelo Wi-Fi.

### Alterar IPs

O único arquivo de endereços é `config/robot_network.env`:

```bash
CBR_BANANA_WIFI_IP=192.168.1.216
CBR_RASPBERRY_WIFI_IP=192.168.1.114
CBR_NOTEBOOK_WIFI_IP=192.168.1.103
CBR_NOTEBOOK_WIFI_IP_WSL=192.168.1.104
CBR_BANANA_USER=banana
CBR_RASPBERRY_USER=rasp
```

`CBR_NOTEBOOK_WIFI_IP` identifica o Ubuntu nativo e
`CBR_NOTEBOOK_WIFI_IP_WSL` identifica o endereço usado pelo WSL. O firewall do
Raspberry permite a porta TCP 7447 para ambos e bloqueia as demais origens.

Use os endereços realmente atribuídos às interfaces. Este arquivo não configura
DHCP ou a rede Linux; reservas DHCP evitam alterações frequentes.
Depois de editar no notebook:

```bash
cd ~/ros2_ws/src/cbr_work
bash configure_robot_network.bash
```

Esse comando apenas copia o arquivo para as placas, atualiza a tabela de firewall
já instalada no Raspberry e reinicia sua bridge **se ela estiver ativa**. Pede
sudo no Raspberry em terminal interativo. Não compila pacotes, reinstala serviços,
habilita boot ou reinicia hardware/processamento. A Banana não precisa de sudo:
suas regras de isolamento não dependem dos endereços Wi-Fi.

Os workspaces provisionados usam symlink-install. Se o IP do Raspberry mudou,
reabra também a bridge do notebook, que carregou o endpoint anterior ao iniciar.
`CBR_BANANA_SSH` e `CBR_RASPBERRY_SSH` permitem indicar endereços SSH de transição.

### Iniciar e parar

Com cabo conectado e robô preparado para energizar os atuadores, execute nas
respectivas placas:

```bash
# Banana
systemctl --user start cbr-banana.service
# Raspberry
systemctl --user start cbr-rasp.service cbr-zenoh.service
```

O serviço Banana inicia hardware/controle; o Raspberry inicia a autonomia; a
bridge apenas conecta o cliente externo. O runner ativa a virtualenv existente
nas placas, carrega ROS/overlay e aguarda o IPv4 Ethernet antes dos launches.
Hardware e processamento não têm restart automático. Linger mantém os serviços
independentes de SSH. Não inicie um launch manual em paralelo ao serviço.

No notebook, em terminais separados:

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash bridge-notebook
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash rviz
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash status
```

Mantenha a bridge aberta. O status esperado sem missão é idle/busy=false.
O RViz usa um nome único por execução e renomeia somente o nó principal `rviz`;
um remapeamento global de nome afeta nós internos e pode desativar assinaturas
na bridge. LiDAR e mapa devem atualizar sem depender de `topic hz`/`echo`.

Para encerrar, conclua/cancele a missão e prepare braço/carga para desligar os
drivers. No Raspberry e depois na Banana:

```bash
systemctl --user stop cbr-rasp.service cbr-zenoh.service
systemctl --user stop cbr-banana.service
```

São comandos de encerramento de software, não de alimentação das placas.
Ctrl+C no notebook encerra apenas o cliente aberto naquele terminal.

### Missão

Confira localização e posição inicial do plano. O plano `cubos_1_2_3` começa em
WS_67; o comando abaixo preserva a estimativa de localização atual.

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash mission cubos_1_2_3
```

O cliente mostra UUID, feedback e resultado da interface existente
`interfaces/action/ExecuteMission`. Depois do aceite, a execução pertence ao
Raspberry. Fechar este cliente, Ctrl+C ou perder Wi-Fi não solicita cancelamento.
O cliente ROS padrão `ros2 action send_goal` instalado cancela ao receber Ctrl+C.

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash cancel UUID_DO_GOAL
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash result UUID_DO_GOAL
```

`status` consulta `/mission/get_status` sem movimentos. `result` consulta o mesmo
UUID, sem reenviar a missão; resultados ficam em memória por 3600 s após o término.
Não há recuperação de execução após restart do mission_manager, replay do feedback
perdido ou reassociação automática de uma query interrompida.

### Configuração mantida

- `scripts/robot_session.bash`: entrada comum dos serviços e clientes.
- `scripts/dds_environment.bash`: seleciona domínio, RMW e XML em cada terminal.
- `scripts/network_config.py`: valida/lê os IPs, sem executar código do arquivo.
- `scripts/zenoh_session.py`: prepara endpoint e executa a bridge.
- `scripts/mission_client.py`: envia missão; cancelamento sempre explícito.
- `scripts/wait_for_ethernet.py`: aguarda o endereço do cabo antes do hardware.
- `scripts/firewall_rules.py`: gera regras a partir do arquivo central.

Os instaladores e templates de provisionamento inicial foram removidos. As
unidades instaladas continuam em `~/.config/systemd/user/cbr-*.service` e o
firewall em `/etc/cbr/isolation.nft` e `/etc/systemd/system/cbr-firewall.service`.
Esses arquivos das placas não foram removidos. Um dispositivo novo exige
provisionamento administrativo; o atualizador de IPs não é um instalador.

Dependências: ROS/rosdep do workspace, virtualenv das placas com acesso a ROS,
logrotate/nftables e o [binário oficial Zenoh 1.10.2](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/tag/1.10.2)
em `~/.local/bin/zenoh-bridge-ros2dds` no Raspberry e notebook. As duas pontas
usam a mesma versão. `deploy_robot.sh` continua apenas sincronizando fontes;
para alterações de código, faça o build necessário no workspace de destino.

Ao atualizar um workspace que já tinha os instaladores removidos nesta limpeza,
o cache de symlink-install pode guardar links quebrados. Antes do próximo build,
limpe somente esses links do pacote (não os arquivos regulares):

```bash
find ~/ros2_ws/build/bringup ~/ros2_ws/install/bringup -xtype l -delete
```

A bridge escuta somente no IPv4 configurado, independentemente do nome da
interface, e o firewall restringe TCP7447 ao notebook. Scouting e REST estão
desabilitados. As bridges não usam
filtros allow/deny: **todos os tópicos, serviços e actions são permitidos por
padrão nas duas direções**, preservando nomes e tipos. Não é necessário cadastrar
cada action nova. Isso inclui cmd_vel, controle de hardware e serviços de escrita
de parâmetros. O acesso de rede continua restrito ao IP do notebook pelo firewall;
o notebook tem controle completo das interfaces ROS expostas nos domínios.

Não aplique limite de frequência em `/tf` ou `/tf_static`: TF reúne publicadores
de partes independentes da cadeia. Imagens e odometria têm redução externa;
scan e transforms não. O timeout Zenoh de get_result é 3600 s nas duas pontas.
QoS transient-local preserva mapa/TF estático para assinantes tardios. Congestão
externa pode perder amostras (`reliable_routes_blocking=false`), sem bloquear
intencionalmente escritores internos. A configuração segue o
[DEFAULT_CONFIG oficial](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/blob/1.10.2/DEFAULT_CONFIG.json5).

O firewall permite DDS por eth0 e entrega local em lo: pacotes destinados ao
IP Ethernet da própria placa são roteados pelo kernel em loopback. Bloqueia
DDS do domínio 10 no Wi-Fi, sem alterar SSH, rotas ou tabelas de outros serviços.
Use rede confiável; esta configuração não implementa TLS/autenticação Zenoh.

### Logs e diagnóstico

O runner usa own_log para drenar stdout/stderr dos nós em arquivos locais,
e o stdout do launch vai ao journal. Isso evita depender do pipe SSH; os testes
de outubro de 2026 registraram bloqueio por acúmulo de ddsi_udp_conn_write em
terminais desconectados. A configuração atual também remove DDS do Wi-Fi.

Logs ROS em `~/.ros/log/cbr-banana` e `~/.ros/log/cbr-rasp` ficam no armazenamento
persistente das placas, não em RAM. O timer instalado verifica cada minuto,
rotaciona arquivos acima de 8 MiB e guarda três rotações; não é quota total.
Remova execuções antigas encerradas durante manutenção.

```bash
# Na placa correspondente
systemctl --user status cbr-banana.service --no-pager -l
journalctl --user -u cbr-rasp.service -u cbr-zenoh.service -n 80 --no-pager
ROS_LOG_DIR=~/.ros/log/cbr-rasp ros2 run bringup follow_logs
# Notebook: ambiente, rotas, sockets e grafo
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash diagnose
```

Para comandos ROS diretos, carregue ROS, overlay e o seletor da máquina antes:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ros2_ws/src/cbr_work/bringup/scripts/dds_environment.bash notebook
ros2 topic hz /scan_front
```

O LiDAR físico produz aproximadamente 4–5 scans/s. Se dados chegam mas o RViz
congela, confira nomes dos nós e TF no timestamp do scan. Há relatos upstream de
[rotas inativas após reusar nomes](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/702)
e [rotas DDS duplicadas após remover assinantes](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/722).
Nomes únicos/remapeamento restrito corrigiram o caso do RViz observado. Reiniciar
somente a bridge Raspberry limpou duplicação em uma medição, sem garantir que o
bug do binário nunca reapareça. Essa recuperação pode interromper queries externas.

### Proteções e validação

O LiDAR mantém proteção serial: erro de aquisição ou ausência de pacotes válidos
por 5 s encerra o driver e desliga o relé. Não monitora presença do notebook.
A barreira da Banana encaminha cmd_vel para cmd_vel_guarded somente com comando,
odometria de rodas e scan recentes; perda de comando/odom por 0,35 s ou scan por
0,8 s publica zero. Verifica recepção e header; mantenha relógios sincronizados.
Watchdogs anteriores e collision_monitor permanecem. O braço pode terminar uma
trajetória já aceita localmente após perder Ethernet; não há corte de torque novo.

Testes locais, com overlay carregado, sem iniciar hardware:

```bash
cd ~/ros2_ws/src/cbr_work
PYTHONPATH="$PWD/bringup:$PWD/mission_manager:$PYTHONPATH" python3 -m pytest \
  bringup/test mission_manager/test lidar/test -q
python3 bringup/test/zenoh_loopback_check.py
```

A integração opt-in usa duas bridges reais, domínios 211/212 e TCP127.0.0.1:17447:
topics, mapa/TF estático, múltiplos writers TF e action simulada com goal, feedback,
result, cancelamento e reconexão. Não equivale a ensaio de missão física.
Já foram observados telemetria, serviços e RViz nas placas. Permanecem necessários
ensaios controlados de perda de Wi-Fi/SSH durante missão, retirada do cabo e parada
física, trajetória do braço, mudança DHCP e missão com duração acima de 40 min.
A suíte ampla já apresentava falhas de planos/parâmetros no baseline anterior;
compare resultados sem mudar lógica competitiva apenas para satisfazer asserções.

Para rollback, em manutenção: pare os serviços, volte à revisão anterior nas três
máquinas e reconstrua. Se for remover este isolamento, desabilite cbr-firewall e
remova somente a tabela inet cbr_isolation. O perfil antigo permitia DDS no Wi-Fi.
