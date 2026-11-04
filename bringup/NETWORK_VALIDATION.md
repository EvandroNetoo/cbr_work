# Validação da separação de rede — 04/11/2026

Este relatório distingue execução local de comissionamento físico. Nenhum
launch físico foi iniciado, nenhuma interface/rota foi alterada e nenhum
comando de movimento foi enviado ao robô. Serviços de usuário foram registrados
na etapa centralizada abaixo; firewall administrativo continua pendente.

## Correção da assinatura do RViz sem depender de leitores auxiliares

O teste anterior com subscribers de diagnóstico comprovava transporte/TF,
mas não comprovava que o RViz mantinha sua própria rota ativa. Joel reproduziu
que `/scan_front` só atualizava no RViz enquanto `ros2 topic hz` rodava e que o
mapa não aparecia. O caso é compatível com o relato upstream #702:
https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/702

Evidência e correção:

- Havia dois RViz com mesmo nome; mesmo após testar um nome global único por
  processo, o próprio RViz continha dois nós com esse nome. O log indicava
  "Publisher already registered for node name" e o grafo confirmava a colisão.
  Os assinantes LaserScan/mapa existiam no DDS, mas não mantinham anúncio remoto.
- Causa de configuração: `Node(name=...)` introduzia remapeamento global
  `__node`, atingindo nós internos do RViz/MoveIt. Os launches workstation e
  telemetry agora não passam `name`; usam ROS args `rviz:__node:=<nome_unico>`.
  Isso renomeia somente o nó principal original `rviz`, preservando nomes
  distintos dos nós auxiliares. Nomes/formatos de topics/services/actions não
  foram alterados.
- Joel fechou os RViz antigos. Abriu-se uma instância corrigida. O Raspberry
  anunciou scan_front, map e map_updates sem subscriber auxiliar. Captura visual
  da janela real confirmou **mapa, câmera e pontos LiDAR**. Duas capturas separadas,
  sem hz/echo/probes inscritos nos sensores, apresentaram mudança em 580 pixels
  vermelhos do scan (919 versus 931 pixels na região de visualização). Isso é
  evidência de atualização da visualização, não medição da taxa exata do display.
- **17 testes aprovados**: incluem dois novos que capturam os argumentos reais
  dos launches e usam rclpy no domínio loopback 217 para verificar que apenas
  `rviz` recebe o nome novo e `rviz_support` mantém seu nome. Testam também nomes
  distintos em duas gerações de launch, além dos contratos de telemetria/Xbox.
- Repetido o procedimento de Joel: executado topic hz por 5 s e encerrado.
  Com apenas o RViz novamente inscrito, a rota scan_front/map permaneceu ativa;
  nova captura ainda mostrava mapa e scan, com 298 pixels vermelhos alterados
  em relação à captura anterior. Taxa observada no leitor temporário: ~4,4–4,6 Hz.
- Não houve restart de hardware/Nav2, envio de goal, comando de motor ou uso
  de um assinante permanente como workaround.

O novo RViz ficou aberto para o operador. A prova anterior baseada em probes
não deve ser usada como confirmação isolada da recepção de outra aplicação.

## Correção de atualização do LiDAR no RViz

Comparação real sem movimento/restart de hardware:

- Banana e Raspberry: aproximadamente 4,49 scans/s, 36 scans com 36 timestamps
  únicos por janela. No notebook eram 70 amostras com 35 timestamps únicos;
  outra janela indicou três cópias por timestamp. QoS do RViz era Best Effort,
  compatível; o tópico era recebido, não era ausência de aquisição serial.
- Idade mediana do scan: Banana 0,281 s; Raspberry 0,274 s; notebook 0,295 s.
  São idades desde o início da aquisição, não apenas atraso de rede.
- Log RViz continha descarte por fila cheia e extrapolação de TF. Na cadeia
  externa, TF amostrado perdia atualizações de publicadores independentes.
- Removido `/tf=15` de pub_max_frequencies na configuração da bridge Raspberry.
  Nenhuma mudança em aquisição LiDAR, Nav2, EKF ou controle. Reiniciada **somente**
  a bridge Raspberry para carregar a configuração e limpar rotas acumuladas;
  PID do processamento continuou 6462, sem restart.
- Depois: **63 scans, 63 timestamps únicos**, todos os publicadores TF recebidos
  nas taxas de origem (EKF ~20 Hz, RSP ~15 Hz, AMCL ~4,5 Hz). Após aquecimento
  do buffer, **43/43** transforms no início e **43/43** no fim da varredura
  resolvidos sem erro, avaliados 1 s após recepção. Essa janela não é garantia
  de jitter máximo nem ensaio de movimento.
- Integração local real aprovada com teste novo de três DDS writers de `/tf`
  formando uma cadeia transformável, além dos testes anteriores de action,
  histórico, filtros, desconexão, resultado por UUID e SIGINT.

A duplicação que crescia ao criar/remover assinantes é compatível com relato
upstream ainda aberto https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/issues/722
(receptor continua com um writer DDS, mas origem pode acumular readers). O
restart limpou a duplicação na janela medida; não foi afirmada correção
permanente do bug do binário 1.10.2. Evitar reinícios desnecessários de assinantes
e observar duplicação se o sintoma voltar. Não foi instalada build experimental
nem introduzido restart automático de hardware/bridge por watchdog novo.

## Verificação de operação após reaplicar o firewall corrigido

Após o operador reiniciar os serviços, consultas sem movimento confirmaram:

- cbr-banana, cbr-rasp e cbr-zenoh em active/running.
- `/mission/get_status` consultado do notebook respondeu idle, busy=false.
- Em aproximadamente 6 s, assinante real no notebook recebeu 27 mensagens de
  `/scan_front`, 118 de `/odom`, 92 de `/tf`, um histórico de `/tf_static` e um
  mapa `/map`. São contagens observadas, não benchmark de taxa ou latência.
- ActionClient no notebook confirmou `/mission/execute` disponível, sem enviar
  goal. `/bt_navigator`, `/controller_server` e `/collision_monitor` responderam
  lifecycle active, através da bridge.

Isso comprova comunicação real de telemetria e serviços via bridge nesta sessão.
Não comprova missão em movimento, precisão de localização, comportamento após
queda de Wi-Fi/Ethernet, segurança física de parada ou inicialização no boot.
Nenhum restart, comando de velocidade ou goal foi enviado pelo agente nesta
verificação. O plano corrente cubos_1_2_3 declara initial_location WS_67; isso
precisa ser compatível com a localização/posição física antes de executá-lo.

## Correção após primeiro start físico dos serviços

Consulta somente de leitura identificou bloqueio de descoberta **local** pelo
firewall gerado. A regra original bloqueava UDP destinado a 10.50.0.0/30 quando
a saída não era eth0. `ip route get` nas duas placas comprovou que o próprio IP
Ethernet tem rota **local dev lo**. Assim, o filtro também bloqueava DDS entre
processos da mesma placa. A conexão TCP entre as bridges estava ativa; logs do
mission_manager indicavam inicialização, enquanto lifecycle managers esperavam
serviços locais e o gate Banana registrava timeout de estados.

Corrigido o gerador para permitir `oifname` eth0 **ou lo**, mantendo os bloqueios
DDS em wlan0/wlan1 e o listener Zenoh restrito ao notebook. **15 testes de
configuração aprovados**, incluindo duas novas verificações de regressão dessa
regra. Isso é validação do gerador/contrato de política, não ensaio do firewall
corrigido no kernel. Arquivos corrigidos sincronizados nas duas placas.

Aplicação da nova regra exige sudo do operador. Não houve reinício de hardware,
publicação de velocidade, envio de goal ou alteração do firewall ativo pelo
agente durante o diagnóstico. O gate Banana já atingiu timeout; após aplicar a
regra, o operador deve realizar reinício controlado em condição física segura.

## Atualização após execução administrativa pelo operador

Nova consulta às placas confirmou `cbr-firewall.service` **active/enabled** nas
duas. O serviço genérico nftables está disabled na Banana. A raiz da Banana está
rw no host neste momento, mas loginctl ainda retorna "Read-only file system" e
Linger=no; não foi reiniciado systemd-logind nem remontado filesystem pelo agente.

O helper foi corrigido e sincronizado na Banana: quando a API falha especificamente
com esse erro e o host está gravável, cria o marcador persistente
`/var/lib/systemd/linger/<usuario>`, conforme a implementação do systemd 255, e
exige confirmação Linger=yes. Outros erros continuam falhando. Não reinicia
logind, SSH ou hardware. Foram aprovados dois ensaios isolados em diretório
temporário: fallback por readonly cria marcador; erro de autorização não cria.
A execução desse ajuste com sudo na Banana ainda depende do operador.

Fonte: https://github.com/systemd/systemd/blob/v255/src/login/logind-user.c

## Configuração centralizada — registro da preparação anterior

Arquivo único: `bringup/config/robot_network.env`. Contém os IPs Wi-Fi de Banana,
Raspberry e notebook e os dois usuários SSH. Valores confirmados nesta sessão:
192.168.1.216, 192.168.1.114 e 192.168.1.103. Deploy, listener/conector Zenoh e
firewall derivam os dados desse arquivo. Não há mais configuração de IP em
`~/.config/cbr/robot.env` ou nas variáveis antigas CBR_WIFI_IP/CBR_ROBOT_WIFI_IP.

Aplicação a partir do notebook: `bash configure_robot_network.bash`. Em um
terminal interativo, esse comando permite autenticar sudo nas placas. Em modo
não interativo, não pede senha e retorna código 3 quando há etapas administrativas
pendentes, imprimindo os comandos necessários. Não inicia hardware/processamento
nem habilita esses serviços no boot. Pode reiniciar somente uma bridge já ativa,
após sucesso das etapas administrativas.

Concluído nesta etapa:

- Compilado somente bringup com symlink nas três máquinas; deploy atualizado.
- Serviços de usuário cbr-banana, cbr-rasp e cbr-zenoh registrados, validados por
  systemd-analyze e mantidos **disabled/inactive**.
- Timer cbr-logrotate habilitado/ativo nas duas placas; Result=success.
- Linger do Raspberry habilitado pelo loginctl do próprio usuário: Linger=yes.
- Configuração instalada da bridge Raspberry e do cliente notebook gerada e
  verificada sem iniciar bridge; regra gerada permite somente 192.168.1.103.
- **35 testes específicos aprovados** (arquivo central, IPs inválidos,
  rejeição de código shell, overrides antigos ignorados, ambiente virtual,
  perfis DDS e barreira de movimento). Teste real local de duas bridges também
  passou em goal/feedback/result/cancel, cache, restrição de cmd_vel, desconexão,
  recuperação por UUID e SIGINT do cliente sem cancelar.
- Corrigidas duas condições de corrida no harness de integração: leitura do log
  por descritor independente (sem mover o offset de escrita do subprocesso) e
  espera pela porta do router antes de iniciar o client.

Pendências comprovadas, sem afirmar conclusão administrativa:

- `sudo -n` requer senha nas duas placas; não foi possível aplicar firewall ou
  registrar a unidade de sistema `cbr-firewall.service`. Nenhuma regra de firewall
  ativo foi alterada. O helper administrativo e as regras estão prontos.
- Banana: `/` em `/dev/mmcblk2p1` é ext4 **ro por configuração explícita no fstab**;
  `/home` em outra partição é rw. Não foi encontrada evidência de remount causado
  por erro no trecho de journal examinado. `loginctl enable-linger` retorna
  "Read-only file system" e Linger=no. `nft` não está instalado. Persistência do
  firewall/linger requer manutenção administrativa dessa imagem; o helper detecta
  filesystem ro e **não** tenta remontar/reparar ou instalar pacotes.
- Raspberry: nft está disponível, raiz gravável, Linger=yes; falta executar o
  helper com sudo. A senha não foi solicitada, armazenada nem embutida em scripts.

Os testes físicos 1–7 continuam pendentes. Bridges e hardware nas placas
permaneceram desligados durante esta preparação.

## Provisionamento da virtualenv (etapa anterior)

A pedido do operador, após a validação inicial:

- Corrigido `robot_session.bash`: os papéis banana/rasp ativam explicitamente a
  virtualenv existente do workspace antes de carregar ROS/overlay; ausência da
  virtualenv impede iniciar o launch. Serviços não dependem de `.bashrc`.
- Testes de ambiente do runner e seletor DDS: **16 aprovados**, com shells sem
  `.bashrc`, CLI/launch interceptados e virtualenv temporária real; nenhum driver
  físico iniciado.
- Executado `deploy_robot.sh` para Banana e Raspberry com sucesso.
- Executado **somente** `colcon build --packages-select bringup --symlink-install
  --executor sequential` nas três máquinas: todos aprovados, um pacote em cada
  build. Não foi solicitado nem executado build de mission_manager nesta etapa.
  O symlink existente desse pacote nas placas já disponibiliza `_get_status`.
- Confirmados nas duas placas: virtualenv Python 3.12 com system-site-packages,
  imports rclpy/serial disponíveis e perfil DDS instalado com somente eth0,
  domínio 10 e descoberta SYSTEM_DEFAULT.
- Instalado Zenoh 1.10.2 aarch64 na Raspberry em `~/.local/bin`; notebook já
  possuía a versão 1.10.2, que foi verificada. Banana não precisa de Zenoh.
  SHA-256 do ZIP ARM recebido:
  `af4ee9ee4b442a88dcff9051c56ff853025efbaf6ffb8405f7bc24a761b7b9da`.
- Corrigida a checagem de versão para tolerar a linha de log emitida pelo binário
  ARM antes da linha exata da versão, sem aceitar versões diferentes.

Na etapa anterior não foram instaladas/habilitadas/iniciadas unidades systemd,
aplicadas regras de firewall, editados `.bashrc` ou alteradas interfaces/rotas. Nenhum launch/bridge
operacional foi iniciado nas placas; a execução do binário limitou-se a
`--version`. Testes físicos e configuração dos serviços continuam pendentes.

## Evidência inicial obtida

- SSH somente de leitura nos destinos de `deploy_robot.sh`: versões de Cyclone
  DDS/RMW e `ip -br addr`. Banana 10.50.0.1/30 em eth0 e wlan1; Raspberry
  10.50.0.2/30 em eth0 e wlan0. Ambas Cyclone DDS 0.10.5.
- Quatro XML validados contra o XSD oficial da tag 0.10.5. Criação real de
  domínio pela `libddsc.so` 0.10.5 local aprovada nos quatro perfis. Para os
  perfis das placas, somente interface/endereço/peers foram substituídos por
  loopback no teste local; **não** foi comprovado bind real a eth0 nas placas.
- Binário oficial Zenoh 1.10.2 x86_64 executado localmente. SHA-256 do ZIP
  recebido: `d6c3ff1c6886b9a284dd2b192a0acbdd5240aea266ad07e8febfcc0b6bce06bc`.
  Configurações efetivamente carregadas por duas bridges reais, adaptadas a
  domínios 211/212, XML loopback e TCP127.0.0.1:17447.
- Teste `bringup/test/zenoh_loopback_check.py`: goal, feedback e resultado da
  interface ExecuteMission; cancelamento explícito por UUID; scan; cache
  transient-local de mapa e TF estático para assinante tardio; conclusão do
  servidor simulado com bridge do notebook parada; consulta de estado após
  reinício da bridge; recuperação explícita de resultado por UUID; SIGINT no
  **cliente fornecido** sem cancelamento do servidor. Tudo local, sem Nav2,
  MoveIt ou driver real executando. Também verificado bloqueio de `/cmd_vel`
  externo pela allowlist.
- Teste ROS da barreira usa publishers/subscribers e timer reais no domínio
  213: comando, scan ou odometria ausente produzem zero; dados presentes
  permitem comando. Testes unitários também rejeitam backlog e timestamp futuro.
- Instanciação real de `MissionManager` no domínio 214/loopback e consulta idle
  aprovadas, sem enviar goals a capacidades físicas.
- Templates systemd renderizados em HOME temporário com `systemctl` substituído
  apenas para teste; `systemd-analyze --user verify` aprovado. Logrotate validado
  em modo debug com state temporário e rotação real de arquivo sintético de
  9 MiB com symlink `latest` (sem rotacionar duas vezes); nenhum serviço real
  foi registrado.
- Gerador nftables conferido; o parser não reportou erro de sintaxe após correção.
  A checagem de ruleset pelo kernel foi **bloqueada por falta de permissão netlink**;
  aplicação/persistência continuam pendentes nas placas.
- Regressão de `base_hardware/test`: **98 aprovados**, usando pyserial 3.5
  instalado somente em `/tmp/cbr-test-deps`; nenhuma serial física aberta.
- Build `colcon build --symlink-install --packages-select bringup mission_manager`
  com underlay do workspace existente. Isso não é rebuild de todos os pacotes.

## Falhas já existentes na regressão

A suíte `bringup/test mission_manager/test lidar/test` foi comparada com uma
cópia dos arquivos **HEAD anteriores às alterações**, criada por `git archive`,
usando o mesmo ROS e interfaces geradas. Falhas reproduzidas no baseline:

- Nav2: expectativa de frequência/tamanho MPPI diferente do YAML; máscara keepout
  esperada com pixels zero, mas arquivo corrente não satisfaz a asserção.
- Missão: rotas/exemplos de cores e stacks, transporte avançado, referência 420,
  limiar follow_wall esperado 100 mas configurado 35, exemplo de precisão,
  e rota `cubos_1_2_3` em ambas as ordens de cores.
- LiDAR: teste usa prefixo USB genérico `platform-x` enquanto o driver
  exige `platform-5310000.usb`; outro espera início angular 307° onde o YAML
  atual usa 0°. Não alterei a ligação do sensor
  ou taxa para satisfazer testes desatualizados sem validação física.
- Um teste de cache Nav2 (`test_nav2_adapter_uses_explicit_start_real_messages_and_disk_cache`)
  apresentou resultado variável entre execuções e também falhou no baseline.

Execução final: **954 aprovados, 12 falhos** nessa suíte. Baseline: **947
aprovados, 13 falhos** (inclui a falha variável do cache Nav2 acima). Todas as
12 falhas finais foram reproduzidas na revisão anterior. Os seis testes novos
incluem quatro da barreira e dois de independência da missão; o teste de bridge
é opt-in e não entra nessa contagem. Somando a suíte da base: **1052 aprovados,
12 falhos**. Os quatro testes do cliente do menu local também passaram
(cancelamento explícito preservado), totalizando **1056 aprovados, 12 falhos**
nesses conjuntos. A primeira coleta sem pyserial foi interrompida; a dependência foi
provida em diretório temporário e os 98 testes da base então passaram.
Não foram alterados planos, geometrias, parâmetros Nav2 ou pinagem para ocultar
essas falhas. Elas exigem reconciliação de intenção/configuração com o operador.

## Pendências físicas

Todos os testes de aceitação 1–7 estão detalhados no README. Ainda não foram
realizados: perda real de rádio/SSH sob missão, retirada do cabo, captura de
tráfego entre placas, medição de parada das rodas, observação do relé sob queda
de Wi-Fi, funcionamento do RViz/MoveIt completo no rádio, boot com linger e
provisionamento real das unidades/firewall, recuperação após mudança DHCP,
missão de duração superior a 40 minutos, sincronização offline de relógios,
ou comportamento do braço com trajetória já aceita ao perder o cabo.

O teste curto confirma o caminho de action e configuração de timeout aceita
pelo binário, não confirma uma action com 40 minutos de duração. O ensaio de
parada da bridge não equivale a perda física de Wi-Fi ou Ethernet.

Baseline utilizado: `5ab95862b96006a2ae4a18c918dc096f0dde8e23`.

## Reprodução da regressão local

```bash
cd ~/ros2_ws/src/cbr_work
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
PYTHONPATH="$PWD/bringup:$PWD/mission_manager:$PYTHONPATH" python3 -m pytest \
  bringup/test mission_manager/test lidar/test -q
# Base requer pyserial (nas placas já é dependência do driver):
python3 -m pip install --target /tmp/cbr-test-deps pyserial==3.5
PYTHONPATH="/tmp/cbr-test-deps:$PYTHONPATH" python3 -m pytest base_hardware/test -q
python3 -m pytest tools/banana_missions/test_mission_client.py -q
python3 bringup/test/zenoh_loopback_check.py
```

## Arquivos entregues

Modificados:

- `bringup/README.md`
- `bringup/config/cyclonedds_banana.xml`
- `bringup/config/cyclonedds_notebook.xml`
- `bringup/config/cyclonedds_rasp.xml`
- `bringup/config/cyclonedds_wsl.xml`
- `bringup/launch/hardware.launch.py`
- `bringup/package.xml`
- `bringup/scripts/dds_environment.bash`
- `bringup/setup.py`
- `bringup/test/test_dds_environment.py`
- `bringup/test/test_dds_network_profiles.py`
- `deploy_robot.sh`
- `mission_manager/mission_manager/node.py`

Criados:

- `bringup/NETWORK_VALIDATION.md`
- `bringup/bringup/base_network_guard.py`
- `bringup/config/robot_network.env`
- `bringup/config/zenoh/notebook.json5`
- `bringup/config/zenoh/rasp.json5`
- `bringup/scripts/firewall_rules.py`
- `bringup/scripts/install_network_root.bash`
- `bringup/scripts/install_services.bash`
- `bringup/scripts/install_zenoh.bash`
- `bringup/scripts/mission_client.py`
- `bringup/scripts/network_config.py`
- `bringup/scripts/robot_session.bash`
- `bringup/scripts/wait_for_ethernet.py`
- `bringup/scripts/zenoh_session.py`
- `bringup/systemd/cbr-robot.service.in`
- `bringup/systemd/cbr-zenoh.service.in`
- `bringup/test/test_base_network_guard.py`
- `bringup/test/test_network_config.py`
- `bringup/test/test_rviz_node_names.py`
- `bringup/test/test_robot_session_environment.py`
- `bringup/test/zenoh_loopback_check.py`
- `configure_robot_network.bash`
- `mission_manager/test/test_network_independence.py`
