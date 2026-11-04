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

## Rede crítica isolada e monitoramento Zenoh

```mermaid
flowchart LR
  B["Banana: drivers, LiDAR, ros2_control\neth0 10.50.0.1/30 · domínio 10"] <-->|"Ethernet · DDS unicast"| R["Raspberry: EKF, Nav2, MoveIt, visão, missão\neth0 10.50.0.2/30 · domínio 10"]
  R --- Z["Bridge Raspberry\nDDS eth0 · Zenoh wlan0:7447"]
  Z <-->|"Wi-Fi · somente Zenoh TCP"| N["Bridge notebook\nDDS loopback · domínio 11"]
  N --- V["RViz, cliente de missão e consultas"]
```

Ethernet não tem gateway nem DNS e não pode sobrepor a rede do hotspot.
Banana usa `eth0` e Wi-Fi `wlan1`; Raspberry usa `eth0` e Wi-Fi `wlan0`.
Os endereços Ethernet existentes foram preservados. Não há script que mude
endereços ou rotas automaticamente. SSH continua pelo Wi-Fi.

Nos XML das placas há **somente eth0**, obrigatória, com endereço fixo.
Multicast de envio e recepção está desabilitado. A descoberta usa os dois peers
Ethernet, incluindo o endereço da própria placa para processos locais; não é
necessário adicionar loopback. `DontRoute=true` e `RedundantNetworking=false`
foram preservados. As opções foram conferidas com o schema 0.10.5 e a biblioteca
instalada. Sem Ethernet não há outro locator configurado. DDS não seleciona
Wi-Fi como alternativa. A bridge Raspberry usa o mesmo XML interno, nunca o
perfil de notebook.

Notebook e WSL usam `lo`, peer `127.0.0.1`, domínio 11 e nenhum multicast DDS.
O transporte externo é TCP; WSL NAT não exige multicast nem regra Hyper-V para
DDS. É necessário acesso TCP do notebook ao Raspberry. Remova regras antigas
criadas exclusivamente para DDS externo depois de confirmar a migração.
`dds_environment.bash` usa `ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT` para
que RMW e bridge respeitem o XML sem acrescentar peers de descoberta.
Todos os processos precisam ser reiniciados para aplicar uma alteração de XML.

### Alterar IPs: um arquivo e um comando

Edite **`bringup/config/robot_network.env` no notebook**. Este é o único arquivo
com IPs Wi-Fi e usuários SSH: Banana, Raspberry e notebook. Não edite os XML,
JSON5, unidades systemd nem `~/.config/cbr/robot.env`. As variáveis antigas
`CBR_WIFI_IP` e `CBR_ROBOT_WIFI_IP` não são mais usadas. O serviço e a bridge do
notebook leem a cópia instalada do mesmo arquivo, e o firewall usa o mesmo IP
permitido. IPs Ethernet e domínio interno permanecem fixos.

```bash
cd ~/ros2_ws/src/cbr_work
nano bringup/config/robot_network.env
bash configure_robot_network.bash
```

O comando valida os dados, compila **somente bringup com symlink** no notebook e
nas placas, faz deploy, registra serviços, habilita o timer de logs e aplica o
firewall/linger via sudo. Quando executado no seu terminal, pede a senha sudo de
cada placa caso necessário. Sem terminal/senha disponível, prepara a parte de
usuário, imprime os comandos administrativos pendentes e termina com código 3;
não afirma que o firewall foi aplicado. Não inicia nem reinicia hardware ou
processamento. Só reinicia a bridge Raspberry se ela **já** estiver rodando e
as etapas administrativas tiverem sido concluídas.

Este arquivo não atribui endereços às interfaces Linux nem configura DHCP. Use
os IPs realmente atribuídos pelo hotspot; reservas DHCP evitam alterações.
Se mudar de rede, atualize os três IPs confirmados e execute novamente o comando.
Se for necessário alcançar um endereço SSH de transição, os overrides
`CBR_BANANA_SSH` e `CBR_RASPBERRY_SSH` continuam disponíveis para o deploy.

### Inventário e dependências

Consultas somente de leitura em 04/11/2026 confirmaram nas duas placas:
Cyclone DDS `0.10.5-1noble.20260305.204044`, ROS Jazzy, Ethernet /30 e os Wi-Fi
acima. RMW Banana: 2.2.3; Raspberry: 2.2.4. Local: Cyclone 0.10.5 e RMW 2.2.4.
O provisionamento autorizado posterior instalou o binário Zenoh na Raspberry
e reconstruiu somente bringup nas três máquinas; nenhuma bridge foi iniciada
nas placas. Veja o registro em NETWORK_VALIDATION.md.

Dependências Linux: ROS 2 Jazzy, `rmw_cyclonedds_cpp`, dependências ROS do
workspace, `curl`, `unzip`, `logrotate`, `nftables`, `iproute2` e, para diagnóstico,
`tcpdump`. Use relógios sincronizados nas placas (chrony/timesyncd ou referência
local disponível sem Internet): mensagens ROS e TF dependem disso; a barreira
rejeita timestamps mais de 100 ms no futuro. Não configure Raspberry/Notebook
como referência de tempo que exija Wi-Fi para a autonomia.

As interfaces são do pacote **interfaces**, em particular
`interfaces/action/ExecuteMission`: goal `{plan_id, start_pose}`, feedback de
passos e resultado `{code, completed_steps, failed_step_id, message}`. Não houve
mudança nos tipos existentes. `/mission/get_status` é uma nova consulta somente
de leitura, `std_srvs/srv/Trigger`, cujo `message` contém JSON.

Nas três máquinas, instale dependências e compile o mesmo checkout. No notebook
as interfaces geradas devem corresponder às das placas; copiar apenas os YAMLs
ou instalar somente ROS Jazzy não fornece os tipos customizados.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to bringup mission_manager
source install/setup.bash
# Nas máquinas que usarão serviços/logs (instalação manual):
sudo apt install logrotate nftables curl unzip tcpdump
```

O script `deploy_robot.sh` continua apenas sincronizando fontes, sem build,
instalação, configuração de rede ou start. Destinos padrão são os SSH já usados
no projeto; podem ser sobrescritos por `CBR_BANANA_SSH` e `CBR_RASPBERRY_SSH`.
Não há senha no script. Execute build nas placas depois da sincronização.

### Dependências de comunicação auditadas

| Caminho | Localização final / transporte |
|---|---|
| Base e braço: raw_joint_states, command_velocities/command_positions, controllers e FollowJointTrajectory | Banana; comunicação com processamento pelo DDS eth0 |
| `/scan_front`, `/imu/data`, sensores VL53, `/wheel/odom`, `/joint_states` | Aquisição/controle na Banana; consumidores Raspberry via eth0 |
| EKF `/wheel/odom` + `/imu/data` → `/odom` + TF | Raspberry; sensor_timeout 0,2 s permite predição, por isso a barreira não usa `/odom` filtrado para verificar aquisição |
| AMCL/map servers, Nav2 e keepout | Raspberry, arquivos de mapas locais; scan/TF/odom internos |
| MoveIt e `manipulation/*`, `/vision/analyze_scene` | Raspberry; actions filhas de controllers da Banana via cabo |
| `/mission/execute` e actions filhas NavigateToPose, FollowWall, manipulação | Servidor e decisões Raspberry; nenhuma action filha depende de notebook |
| Serial Mariola/LeRobot, GPIO do relé, I²C/VL53 e câmera | Recursos locais físicos; não são conexões IP ao notebook |
| `deploy_robot.sh` | SSH/rsync Wi-Fi somente no provisionamento, não na execução |
| Gerador de planos/planner_process e dashboard em tools | Ferramentas opcionais de preparação, não dependências da execução de plano instalado; não iniciadas pelos serviços |
| `tools/banana_missions/run_mission.sh` e menu local | Cliente local Banana no domínio 10, não inicia a stack. Mantém semântica existente: Voltar/arquivo de cancelamento e sinais do menu cancelam explicitamente o goal. Não usar esse cliente como cliente remoto que deve desconectar sem cancelamento |

O seletor `fastdds` e `robot.launch.py` ficam disponíveis para diagnóstico
legado; não são perfis de operação isolada. Todos os serviços novos forçam
Cyclone e o XML do papel escolhido. A descoberta não depende de hotspot,
servidor externo de descoberta nem notebook. O menu local foi preservado
porque mudar seu botão Voltar mudaria uma intenção explícita do operador.

### Instalar e configurar Zenoh

A versão fixada é **zenoh-bridge-ros2dds 1.10.2**, igual nas duas pontas. Os nomes
e formatos vieram do [DEFAULT_CONFIG da versão](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/blob/1.10.2/DEFAULT_CONFIG.json5)
e do [README oficial](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/tree/1.10.2).
O instalador usa o artefato oficial GNU Linux x86_64 ou aarch64 e instala apenas
`~/.local/bin/zenoh-bridge-ros2dds`; não instala o plugin genérico `zenoh-plugin-dds`,
nem adiciona repositórios apt. A biblioteca DDS embutida na bridge é independente
da biblioteca do RMW; o teste local exercitou sua interoperabilidade real.

No Raspberry e no notebook:

```bash
cd ~/ros2_ws
bash src/cbr_work/bringup/scripts/install_zenoh.bash
```

O script imprime SHA-256; `CBR_ZENOH_SHA256` permite exigir um hash obtido por
canal confiável. O download é HTTPS de release fixada; não há assinatura
adicional verificada pelo script. Para outra arquitetura, provisione um binário
oficial compatível explicitamente, sem trocar automaticamente a versão.
`CBR_ZENOH_BIN` permite selecionar seu caminho.

Os arquivos `config/zenoh/{rasp,notebook}.json5` são JSON válido, aceito como
JSON5. O launcher gera um arquivo privado por perfil e insere o endpoint:

- Raspberry router: listener **somente no IPv4 atribuído a wlan0**, porta 7447.
  `CBR_RASPBERRY_WIFI_IP` vem do arquivo único e é conferido contra wlan0.
- Notebook client: nenhuma porta de escuta; conexão explícita a
  `CBR_RASPBERRY_WIFI_IP:7447`, vindo do mesmo arquivo. Nenhum IP na linha de comando.
- Scouting multicast e gossip desabilitados; sem REST, sem router extra,
  sem namespaces adicionais e uma única bridge por domínio/máquina.
- A allowlist é direcional. Sai do robô: TF, scan, mapas, odometria, juntas,
  câmera/debug de visão a 2 Hz, costmaps, cena MoveIt e estado da missão. Entram: estimativa
  de pose, goal/point RViz, serviços de consulta de lifecycle/parâmetros e planejamento, e actions
  `/mission/execute`, `/navigate_to_pose`, `/move_action`, `/execute_trajectory`.
  Essas actions permitem movimento deliberado pelo operador, como no RViz.
  Serviços de torque, drivers, parâmetros genéricos e `/cmd_vel` externo não
  são expostos. Teleop de workstation não está habilitado nesta allowlist.
- `action_servers`/`action_clients` encaminham a action inteira: goal,
  status, feedback, result e cancel; não se deve filtrar manualmente seus
  tópicos e serviços ocultos como se fossem interfaces independentes.
- `get_result=3600.0` nas duas pontas permite missões de até 60 minutos antes
  de expirar a query; não é um timeout de execução da missão. Para missões
  maiores, aumente nas duas pontas. `send_goal` e `cancel_goal`: 10 s.
- QoS DDS é descoberto pela bridge; cache transient-local multiplicador 10
  atende mapas e múltiplos publicadores de `/tf_static`. Não aplique limite de
  frequência a `/tf_static` **nem a `/tf`**. TF dinâmico reúne publicadores
  independentes (AMCL, EKF, robot_state_publisher): amostrar o tópico como uma
  única mensagem pode perder elos da cadeia e congelar LaserScan no RViz.
  Somente odometria e imagens têm redução externa, sem alterar dados internos. `reliable_routes_blocking`
  é false: congestão de monitoramento pode perder mensagens, em vez de bloquear
  a publicação interna. Visualização não é canal de segurança.

### Restringir o acesso de rede

O bind Wi-Fi não autentica clientes. Use hotspot dedicado/confiável e firewall
para que somente o notebook autorizado alcance a porta. Não publique a porta
7447 na Internet. Para rede não confiável, provisione TLS/mTLS/VPN antes do uso;
estes arquivos não prometem autenticação ou criptografia.

O comando central aplica regras com `install_network_root.bash`, usando sudo.
Ele valida antes de aplicar e substitui **somente** a tabela `inet cbr_isolation`
em uma transação nft. A tabela bloqueia DDS UDP do domínio 10 (9900–10039) nas
interfaces Wi-Fi, impede saída UDP para 10.50.0.0/30 fora de eth0 e lo e restringe
TCP7447 na Raspberry ao `CBR_NOTEBOOK_WIFI_IP` em wlan0. Não altera SSH,
endereços, DHCP, DNS ou rotas. Não executa `flush ruleset`.

Persistência: `/etc/cbr/isolation.nft` e `cbr-firewall.service` de sistema,
habilitado no boot, separado dos serviços de usuário do robô. Uma cópia anterior
das regras CBR é mantida em `isolation.nft.previous`. O helper exige nftables
previamente instalado; não instala pacotes nem substitui `/etc/nftables.conf`,
e não habilita o serviço genérico de nftables. Se `/etc` ou `/var/lib/systemd`
estiverem em filesystem somente leitura, ele interrompe sem tentar remontagem. Um firewall preexistente ainda pode bloquear o
accept; revise seu ruleset com privilégio administrativo.

Para inspecionar sem aplicar, o gerador usa o arquivo central automaticamente:

```bash
python3 bringup/scripts/firewall_rules.py rasp
# Nas placas, com permissão:
sudo nft list table inet cbr_isolation
systemctl status cbr-firewall.service
```

Estado atual: serviços de usuário registrados e timer de logs ativo nas duas
placas; firewall de sistema ativo/habilitado nas duas; linger ativo na Raspberry.
Na Banana, falta executar o helper atualizado com sudo para persistir/confirmar
linger. O host está rw, mas a API de logind ainda reporta readonly; o helper trata
esse caso pelo marcador persistente do systemd, sem reiniciar logind ou SSH.
Se o host voltar a ro, o helper continua bloqueando escrita até manutenção.
Detalhes em NETWORK_VALIDATION.md. Hardware e bridges continuam desligados.

A saída para o IP Ethernet da própria placa é roteada pelo kernel em `lo`
(`ip route get 10.50.0.1` na Banana; `.2` na Raspberry). O firewall precisa
permitir esse caminho local: bloqueá-lo impede os processos da mesma placa de
se descobrirem. A exceção de loopback não permite tráfego entre placas por Wi-Fi.
Depois de atualizar essa regra, reaplique o helper administrativo nas duas
placas. Se o gate de hardware já registrou timeout, faça um reinício controlado
pelo operador, em condição física segura; o agente não reinicia atuadores.

### Iniciar as placas sem depender de SSH

Use serviços de usuário systemd com **linger**. Há um único caminho de start:
`robot_session.bash` seleciona ambiente e executa os launches existentes. Os
serviços chamam esse mesmo script. Para `banana` e `rasp`, o runner ativa
`$CBR_WORKSPACE/.venv` (padrão `~/ros2_ws/.venv`) antes de carregar ROS e overlay,
preservando `VIRTUAL_ENV` e a seleção de Python dos drivers sem depender do
`.bashrc`. Se a virtualenv não existir/for inválida, não inicia o launch. Use a
virtualenv existente das placas, com acesso aos pacotes ROS do sistema; não a
recrie nem reinstale dependências automaticamente. Bridge e clientes não ativam
essa virtualenv de hardware. Não execute launch manual em paralelo ao
serviço. Os comandos abaixo iniciam hardware; execute-os somente durante a
operação autorizada do robô, depois da revisão de portas/calibrações/YAMLs.

Na Banana, preparar (não inicia hardware):

```bash
cd ~/ros2_ws
bash src/cbr_work/bringup/scripts/install_services.bash banana
sudo loginctl enable-linger "$USER"
systemctl --user enable --now cbr-logrotate.timer
```

Na Raspberry, preparar (não inicia autonomia):

```bash
cd ~/ros2_ws
bash src/cbr_work/bringup/scripts/install_services.bash rasp
sudo loginctl enable-linger "$USER"
systemctl --user enable --now cbr-logrotate.timer
```

Iniciar a Banana e depois o processamento Raspberry:

```bash
# Banana
systemctl --user start cbr-banana.service
# Raspberry
systemctl --user start cbr-rasp.service
systemctl --user start cbr-zenoh.service
```

Após comissionamento, inicialização no boot é opcional:
`systemctl --user enable cbr-banana.service` na Banana;
`systemctl --user enable cbr-rasp.service cbr-zenoh.service` na Raspberry.
Linger torna os serviços independentes de login/SSH. O runner aguarda até 60 s
pelo IPv4 /30 esperado em eth0 antes de iniciar qualquer launch físico. Não
exige carrier: sensores podem iniciar sem a outra placa. Se o endereço continuar
ausente, não inicia o launch; corrija o provisionamento e faça start manual.
Não há repetição automática que reinicie motores/atuadores. A bridge reinicia
após falha a cada 10 s, independentemente do processamento. A ausência de Wi-Fi
pode impedir seu bind sem impedir `cbr-rasp.service`. Após mudança de DHCP,
atualize o arquivo central e execute `configure_robot_network.bash` no notebook.

`Restart=no` vale para hardware e processamento. Falhas reais demandam inspeção
e start explícito; nenhuma bridge é dependência `Requires`/`BindsTo` da missão.
SIGINT de encerramento dá aos nós até 45 s para finalizar, inclusive desligar
o relé do LiDAR em shutdown deliberado. Não use restart em teste de queda de
Wi-Fi. Comandos ROS enviados a partir de outro SSH não pertencem ao serviço.

Para debug em primeiro plano, depois de parar o serviço correspondente:

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash banana port:=/dev/ttyUSB0
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash rasp map:=arena
# Bridge Raspberry manual, em outro terminal:
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash bridge-rasp
```

Estes comandos manuais continuam associados ao terminal; o método para competição
é systemd. Argumentos permanentes de launch podem ser colocados em um override
systemd de `ExecStart`, mantendo o mesmo runner e perfil.

### Logs e os testes de outubro de 2026

O registro de 26/10/2026 identificou `ddsi_udp_conn_write ... retcode -1`, cerca
de 64 KiB de saída acumulada por processo e bloqueio compatível com pipes SSH
sem consumidor. Os registros disponíveis não provam a falha inicial de coleta
no hardware. A configuração anterior priorizava Ethernet, mas ainda anunciava
Wi-Fi, permitindo tentativas DDS durante a queda.

Agora DDS crítico não anuncia Wi-Fi. O runner crítico define
`OVERRIDE_LAUNCH_PROCESS_OUTPUT=own_log`: stdout **e** stderr dos nós vão a
arquivos locais, drenados pelo launch, incluindo launches incluídos. O stdout
do launch vai ao journal do serviço, sem pipe de SSH. O seletor DDS continua
limpando a variável em terminais comuns, preservando o uso de desenvolvimento.

Logs ficam em `~/.ros/log/cbr-banana` ou `cbr-rasp`; o timer instalado verifica
cada minuto e faz `copytruncate`, 8 MiB, três rotações, sem comprimir as placas.
Isso não é quota de disco: um surto pode exceder o limite entre verificações,
e execuções antigas deixam diretórios. Revise `du -sh ~/.ros/log/cbr-*` e remova
execuções **encerradas** na manutenção. Copytruncate pode perder poucas linhas
durante a rotação; não é armazenamento de auditoria sem perdas.

```bash
systemctl --user status cbr-banana.service      # ou cbr-rasp / cbr-zenoh
journalctl --user -u cbr-rasp.service -n 80
journalctl --user -u cbr-zenoh.service -f
systemctl --user status cbr-logrotate.timer
ROS_LOG_DIR=~/.ros/log/cbr-rasp ros2 run bringup follow_logs
```

Queda do SSH de visualização encerra apenas o visualizador. Para parar hardware
intencionalmente, use `systemctl --user stop cbr-banana.service`; parar bridge
não para nem reinicia hardware ou missão.

### Notebook: bridge, RViz e missão

Em cada terminal ROS, carregue ROS, overlay e perfil (pare daemons antigos
após a migração). Nenhum nó crítico deve ficar no notebook.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source src/cbr_work/bringup/scripts/dds_environment.bash notebook
ros2 daemon stop
```

Terminal 1, conexão ao IPv4 Wi-Fi confirmado da Raspberry:

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash bridge-notebook
```

Terminal 2, RViz:

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash rviz
```

Terminal 3, executar exatamente a interface existente:

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash mission cubos_1_2_3
# Alternativa: sair depois do aceite sem acompanhar feedback:
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash mission cubos_1_2_3 --detach
```

O cliente imprime o UUID aceito. Fechar terminal, SIGINT, SIGHUP ou SIGTERM
**somente desconectam o cliente**, sem chamada cancel. A perda do Wi-Fi também
não é cancelamento. O servidor é dono da execução, com actions filhas locais
às placas. A ausência de leitor de feedback não interrompe a missão; a função
de feedback já captura exceções. Um processo Raspberry encerrado ou uma falha
real das dependências continua podendo abortá-la: não há persistência da execução
através de reboot ou restart do mission_manager.

O comando ROS padrão ainda funciona:

```bash
ros2 action send_goal /mission/execute interfaces/action/ExecuteMission \
  "{plan_id: 'cubos_1_2_3', start_pose: ''}" --feedback
```

**Na versão Jazzy instalada, esse cliente padrão cancela ao receber Ctrl+C.**
Para operar com desconexão sem cancelamento, prefira o runner acima. Se a queda
ocorrer antes da confirmação do aceite, não reenvie às cegas: o primeiro goal
pode já ter sido aceito. Consulte o estado.

Após reconectar Wi-Fi/bridge:

```bash
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash status
# Recuperar explicitamente resultado pelo UUID conhecido, sem reenviar goal:
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash result UUID_DO_GOAL
# Cancelar explicitamente apenas esse goal:
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash cancel UUID_DO_GOAL
```

`get_status` informa `status`, `busy`, índices, UUID atual/último e plan_id.
É um snapshot em memória do processo, não histórico persistente; contadores
podem mudar durante a consulta. O servidor retém resultados por 3600 s **após**
o término. O comando `result` inicia nova consulta ao mesmo UUID, não retoma a
sessão antiga nem repete a missão. Goal expirado/desconhecido retorna status
UNKNOWN. Feedback perdido não é reproduzido e não há reassociação automática do
cliente a uma action após perda da bridge. TF estático/mapas usam cache para
novos assinantes; retorne ao RViz e confira estado atual antes de comandar.

### LiDAR e parada por perda de dados críticos

`lidar_node.py` publica `/scan_front` com QoS sensor_data. Aquisição e relé são
locais à Banana; não há assinatura de presença do notebook. `lidar_driver.py`
lê serial em thread, verifica checksum e considera falha real a ausência de
pacotes válidos por 5 s, erro serial ou encerramento do processo. O shutdown
libera GPIO e desliga relé ativo baixo P7 (gpiochip1/266); o launch propaga a
saída do driver para parar o perfil de hardware. Esses mecanismos e os YAMLs
do sensor foram preservados. A correção é retirar dependência de Wi-Fi/SSH,
não retirar proteção de aquisição ou manter relé ligado após falha real.

No perfil distribuído, todo `/cmd_vel` (TwistStamped) passa pela nova barreira
local da Banana e chega ao controller em `/cmd_vel_guarded`. Sem comando válido
por 0,35 s, sem `/wheel/odom` por 0,35 s ou sem scan por 0,8 s, publica zero a
20 Hz. Verifica tempo monotônico desde recepção **e** idade do header, impedindo
que backlog antigo reative movimento. Na volta de todos os dados válidos, os
comandos atuais voltam a passar; não há latch que cancele a missão. Clock incorreto
também bloqueia movimento. A barreira não modifica velocidades nem a lógica
competitiva, e não confia em odometria predita pelo EKF para atestar sensor vivo.

Proteções anteriores permanecem: collision_monitor exige scan com source_timeout
1 s, TF tem tolerância limitada, controlador Nav2 limita espera por costmap,
base_controller tem reference_timeout 1,5 s e driver físico zera rodas sem
comando por 0,30 s. Se a barreira morrer, o launch de hardware encerra e esses
timeouts ainda existem. Perda só do LiDAR bloqueia também movimentos diretos de
manipulação/parede, não apenas Nav2. Perda do cabo deixa a Banana sem novos
comandos mesmo se o Raspberry continuar predizendo odometria. Nav2 pode abortar
ou aguardar segundo seus próprios timeouts; não prometa continuar a missão após
perda de dados críticos.

O braço pode terminar uma trajetória já aceita pelo controller local antes da
queda do cabo. Não foi introduzido corte de torque/restart automático: isso
pode derrubar carga. O estado seguro físico, distâncias de parada, relógios,
watchdogs da placa de motores e comportamento do braço precisam de validação
nas placas, sem pessoas na área de movimento. A barreira de software não é
um E-stop certificado e não cobre falha total do processo/SO/energia.

### Aceitação física: testes 1–7

Antes de qualquer movimento, valide no cavalete/área controlada e capture logs
locais e tráfego. Nunca desligue a alimentação do sensor para simular queda de
Wi-Fi. Não faça o primeiro teste de Ethernet com carga no braço.

| Teste | Procedimento | Evidência esperada |
|---|---|---|
| 1 Normal | Serviços nas placas; duas bridges; RViz e missão curta autorizada | Sensores/TF/mapas estáveis, action com feedback/resultado; sem nós de autonomia no notebook |
| 2 Wi-Fi | Missão aceita, desconectar notebook; depois testar desativar wlan0 da Raspberry pelo console local | DDS eth0 continua, scan/odom e relé ativos, missão continua, serviços não reiniciam; SSH pode cair |
| 3 Ethernet | Com Wi-Fi conectado, retirar cabo em condição física segura | Nenhum DDS por Wi-Fi, `/cmd_vel_guarded` zero após no máximo 0,35 s + ciclo de 50 ms desde último comando recebido; rodas param segundo dinâmica/watchdogs; validar braço separadamente |
| 4 Action | Executar goal normal, um goal cancelado explicitamente por UUID, outro com terminal fechado | Resultado normal, cancelamento explícito, fechamento sem cancelamento; executar também missão >40 min para validar timeout real |
| 5 Reconexão | Reativar Wi-Fi com mesmo IP; se IP mudou, ajustar endpoints/firewall e reiniciar só bridges | RViz/estado retornam; consulta por UUID sem novo goal; feedback antigo não reaparece |
| 6 Tráfego | Capturar eth0 e wlan nas placas durante testes 1–5 | DDS entre 10.50.0.1/2 somente eth0, TCP7447 somente Wi-Fi/cliente permitido |
| 7 Regressão | Build e testes abaixo; comparar comportamento de navegação/manipulação no robô | Nenhuma alteração involuntária de trajetórias, interfaces ou proteção |

Na falta de sincronização, conserte relógios; não aumente timeouts para esconder
dados antigos. Se o relé cair durante teste 2, verifique primeiro status do serviço
de hardware e exceção serial, sem atribuir automaticamente a falha ao Zenoh.

### Diagnóstico e prova de tráfego

```bash
# Placas: source do perfil correto em terminal com overlay já carregado
source ~/ros2_ws/src/cbr_work/bringup/scripts/dds_environment.bash banana  # ou rasp
printenv ROS_DOMAIN_ID CYCLONEDDS_URI RMW_IMPLEMENTATION
ip -br addr
ip route
ip route get 10.50.0.2  # Banana; na Raspberry use 10.50.0.1
ss -lunp
ss -ltnp '( sport = :7447 )'
ros2 node list --no-daemon --spin-time 5
ros2 topic hz /scan_front
ros2 topic hz /wheel/odom
ros2 topic echo /cmd_vel_guarded --once

# Em terminais distintos da Banana; Raspberry usa wlan0:
sudo tcpdump -ni eth0 'udp and host 10.50.0.1 and host 10.50.0.2'
sudo tcpdump -ni wlan1 'udp portrange 9900-10039'
# Raspberry: TCP bridge deve aparecer com destino/origem do notebook permitido:
sudo tcpdump -ni wlan0 'tcp port 7447'
# Notebook: este comando já seleciona domínio 11 e mostra rotas/sockets/ROS:
bash ~/ros2_ws/src/cbr_work/bringup/scripts/robot_session.bash diagnose
```

Para provar ausência de DDS entre placas pelo Wi-Fi, observe a captura **durante
a retirada do cabo** e confira firewall e locators/processos antigos. Nenhuma
entrada na captura não é suficiente se não houver tráfego DDS ativo no teste.
Não espere taxa idêntica no RViz: há redução externa de odometria/câmera; TF e scan não são limitados.

Problemas frequentes:

- Bridge não abre: IP não pertence a wlan0, arquivo central incorreto ou ausente, versão
  diferente de 1.10.2, binário de arquitetura errada, firewall ou porta ocupada.
  Confira journal e `ss`; não mude o bind para `0.0.0.0` como solução.
- Não há descoberta local: overlay/XML/domínio errado, daemon antigo ou mais
  de 65 participantes. Pare daemon antigo e nós duplicados; não amplie peers
  nem habilite multicast Wi-Fi para corrigir isso.
- Tipo customizado desconhecido: compile `interfaces` do mesmo checkout e
  carregue `install/setup.bash` antes dos clientes. Compare `ros2 interface show`.
- RViz incompleto: confira nomes/QoS com `ros2 topic info -v`; expanda as duas
  allowlists de forma direcional se um display novo exigir outro tópico.
  Plugins internos de parâmetros/controllers do MoveIt não estão liberados
  indiscriminadamente; planejamento/cena e actions declaradas estão expostos.
- Bridge caiu durante get_result: consulte estado e faça `result UUID`; nunca
  reenvie automaticamente. A bridge TCP tende a reconectar ao mesmo endpoint,
  mas uma query em andamento pode falhar e não é retomada automaticamente.
- LiDAR/mapa só aparecem enquanto `ros2 topic hz` ou `echo` roda: confira o
  nome dos nós do RViz, não mantenha um leitor auxiliar como solução. O launch
  usa remapeamento **restrito ao nó original `rviz`** (`rviz:__node:=...`) e um
  nome único por abertura. Um remapeamento global `__node:=...` também renomeia
  nós internos e pode gerar colisões e perda das assinaturas na bridge. Apenas
  tornar o nome global aleatório não resolve essa colisão interna. Depois da
  atualização, feche os RViz antigos e abra pelo runner normalmente. Não requer
  restart de drivers/Nav2. [Relato upstream de rota inativa](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/702).
- Scan chega mas RViz congela: confira TF no timestamp do início e fim da
  varredura. Não limite `/tf` por frequência na bridge; aumentar a fila do RViz
  não corrige transforms ausentes. Verifique relógios e cadeia map→odom→base→LiDAR.
- Mensagens com timestamps idênticos repetidos no notebook podem indicar rotas
  DDS duplicadas após ciclos de criação/remoção de assinantes na bridge. Há
  [relato upstream compatível](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/722).
  Na sessão observada, reiniciar **somente** `cbr-zenoh.service` eliminou a
  duplicação. É uma recuperação, não garantia de correção definitiva da versão;
  pode interromper queries externas em andamento, preservando os nós autônomos.
- Base não move: idade do header, relógios, scan, odometria bruta, barreira,
  lifecycle do Nav2 e controller. Não contorne `/cmd_vel_guarded`.

### Testes de software e limites da validação

Teste local opcional, sem launches físicos, com bridges reais em loopback,
domínios 211/212 e porta TCP17447:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 src/cbr_work/bringup/test/zenoh_loopback_check.py
```

Usa servidor simulado da **mesma** `ExecuteMission`, scan, mapa e `/tf_static`
reais em ROS. Exercita descoberta, feedback, resultado, cancelamento, cache
transient-local, término com bridge externa parada e consulta após reconexão.
Não testa LiDAR serial, Nav2 em movimento, GPIO, cabo físico ou rádio.
Para regressão: `colcon test --packages-select bringup mission_manager` ou
pytest nos diretórios `bringup/test`, `mission_manager/test`, `lidar/test` e
`base_hardware/test` com o overlay e os módulos fonte no PYTHONPATH. O relatório
desta implementação está em [NETWORK_VALIDATION.md](NETWORK_VALIDATION.md).

### Rollback e arquivos de provisionamento

Antes de migrar, guarde a revisão anterior (`git rev-parse HEAD`), XMLs,
configuração de rede e unidades existentes. Para rollback em manutenção:

1. Pare unidades CBR nas placas e bridges/cliente no notebook; desabilite unidades
   CBR habilitadas. Nunca inicie launch legado em paralelo.
2. Remova somente `inet cbr_isolation` (`sudo nft delete table inet cbr_isolation`)
   e desabilite `cbr-firewall.service`, caso tenham sido instalados para esta migração.
3. Restaure checkout/XMLs anteriores nas três máquinas, reconstrua e recarregue
   overlay, perfil e daemon. Remover só o Zenoh não restaura DDS externo.
4. Os launches anteriores permanecem no histórico Git; `robot.launch.py`
   monolítico não foi alterado, mas exige perfil DDS deliberadamente compatível
   com a máquina. O histórico anterior permitia DDS Wi-Fi e deixa de garantir
   o isolamento exigido aqui.

Instalação manual necessária: build do workspace nas três máquinas; binário
Zenoh nas duas pontas; IPs confirmados no arquivo central; unidades de usuário e linger nas placas; timer/logrotate; firewall
revisado e sua persistência; sincronização de relógios. Deploy, build de bringup
e instalação do binário Zenoh na Raspberry já foram executados conforme o
relatório. A configuração central registra os serviços de usuário e tenta
aplicar firewall/linger com sudo; consulte as pendências do relatório. Nenhum
hardware foi acionado e endereços/rotas não foram alterados.
