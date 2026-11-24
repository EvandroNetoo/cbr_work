# base_hardware

Driver Python exclusivo da base Mariola. Ele recebe as quatro velocidades em
`/base_hardware/command_velocities` e publica posição/velocidade dos
encoders em `/base_hardware/raw_joint_states`. Esses tópicos são internos;
o `/joint_states` público pertence ao `joint_state_broadcaster`.

Porta da expansão, IDs, inversões, escala de velocidade e ticks por volta ficam
todos em `config/hardware.yaml`. O brick permanece na SERIAL0, como no exemplo
validado. Com os valores atuais, `100 = 11 rad/s`; com raio de 0,034 m, isso
corresponde a aproximadamente 0,37 m/s na borda da roda.

Ao iniciar, o driver lê `obtem_calibracao_motores()` do brick e usa o
primeiro valor para a placa dianteira esquerda e o segundo para a direita.
Cada `calibracao_manual` recebe `(abs(valor) * 2, -abs(valor) * 2)` com o
multiplicador definido em `hardware.calibration_multiplier`. Os PID do brick e
da expansão e os ajustes de freio também estão em `config/hardware.yaml`.
Uma leitura inválida ou uma placa que não confirme a configuração impede a
partida do driver.

O bridge limita proporcionalmente as quatro rodas a `11 rad/s`, preservando a
direção do comando mecanum. Zero permanece uma parada inequívoca; qualquer
alvo não nulo recebe pelo menos magnitude `4` na escala física para compensar
a zona morta dos motores.

As leituras de encoder permanecem a 30 Hz. Alvos que resultam no mesmo comando
físico `-100..100` não são reenviados em todo ciclo; um heartbeat de 5 Hz mantém
o controlador atualizado. Mudanças e transições para zero são imediatas.

O launch expõe rollback para esse comportamento:

```bash
ros2 launch base_hardware driver.launch.py \
  deduplicate_commands:=true command_heartbeat_hz:=5.0
```

Os argumentos sobrescrevem os defaults de `config/hardware.yaml`. Use
`deduplicate_commands:=false` para reproduzir uma escrita a cada ciclo. Execute
o primeiro teste físico com o
robô suspenso. Quando uma virtualenv está ativa, o launch executa o driver com
`$VIRTUAL_ENV/bin/python`, permitindo usar as bibliotecas instaladas nela sem
configuração adicional.

## Rosto animado no OLED

O `driver.launch.py` também inicia `mission_face_node`, em processo separado do
controle dos motores. Os perfis `bringup hardware.launch.py`,
`bringup robot.launch.py` e `base_bringup real.launch.py` incluem esse launch,
portanto a tela inicia junto da base. As animações de `MariolaZero/libs/main.py`
estão embarcadas em `base_hardware/face_animation.py`; o deploy precisa somente
do pacote ROS, sem acesso à pasta `MariolaZero`.

Na Banana Pi, instale a biblioteca do display no Python usado pelo launch:

```bash
sudo apt-get install python3-luma.oled python3-pil
```

Para uma virtualenv sem acesso aos pacotes do sistema, instale `luma.oled`
nessa virtualenv com `python -m pip install luma.oled`.

O nó assina `/mission/state` (`interfaces/msg/ManipulationState`) com QoS
reliable/transient_local e profundidade 1, igual ao publicador da missão.
Assim, uma tela ligada depois do início da missão recebe o snapshot atual.
A animação roda a até 20 FPS, mesmo quando nenhuma nova mensagem é publicada.
Uma expressão nova substitui a anterior imediatamente, sem aguardar o fim
da animação. Mensagens repetidas mantêm o movimento sem reiniciar o ciclo.

Durante `navigate`, o rosto mantém os 128×64 pixels originais, sem legenda
sobreposta. A expressão atenta mantém um sorriso discreto, com olhadas suaves
para os dois lados e retorno ao centro num ciclo de 6 segundos. A cabeça acompanha
levemente o olhar, sem trocar o formato da boca. Ao receber um destino novo, uma placa ocupa a tela inteira por
2 segundos, com o código da área em letras de 21 a 42 pixels de altura.
Depois o rosto volta por 4 segundos e a placa se repete, num ciclo de 6 s.
Identificadores longos rolam sem reduzir as letras abaixo de 21 pixels.
O indicador animado mostra atividade, sem estimar distância ou porcentagem
de chegada. [Ver prévia das animações](docs/faces_preview.gif).

O destino chega por `/mission/navigation_target` (`std_msgs/msg/String`,
reliable/transient_local, profundidade 1). O parâmetro `navigation_target_topic`
existe tanto em `face.yaml` quanto na configuração do gerenciador e deve apontar
para o mesmo tópico. Uma tela iniciada durante a navegação recebe o destino
retido. A placa aparece somente na operação `navigate` com estado conhecido;
sem destino disponível, mantém apenas o rosto. Ao trocar de operação ou perder
o publicador, o destino anterior deixa de ser exibido.

Durante `pick`, o ID alvo ocupa o lugar do rosto em números grandes e fixos,
com a garra e o cubo animados à direita. O gerenciador publica o ID real do
`PickObject.Goal` em `/mission/pick_target` (`std_msgs/msg/String`,
reliable/transient_local, profundidade 1), antes de enviar a coleta.
Sem ID disponível, a tela mostra `--`. A prévia usa o ID 3 como exemplo.

O campo `active_operation` de `/mission/state` mantém a última ação visual
recebida. Navegação e análise selecionam o rosto ao serem despachadas;
`place_on_shelf`, `retrieve` e `store`, que não fazem percepção interna,
já selecionam o rosto quando a operação é escolhida. Toda fase `OBSERVING`
seleciona `analyze_scene`, inclusive dentro de outra operação. Nas ações
com percepção, o rosto da coleta ou do depósito aparece após confirmar o
alvo. Na SH, isso precede a preparação do braço em `home` e na pose baixa;
em stack e PP, precede o cálculo da pose após concluir o alinhamento.
Localizar o alvo apenas para centralizar a base mantém o rosto de análise.
Feedback `APPROACHING`,
`GRASPING`, `RETREATING` e `RELEASING` selecionam a manipulação correspondente.
Preparação, recuperação e ajustes laterais mantêm o rosto atual.
Concluir uma action não restaura expressões anteriores, mesmo em execução
paralela. Por exemplo: navegação → análise → ajuste lateral (mantém análise)
→ nova análise (mantém o movimento) → coleta. O estado visual é limpo nos
limites da missão. O inventário incerto continua selecionando o rosto `triste`.

O perfil `config/face.yaml` usa `show_menu_when_idle: true`: o nó também
assina `/mission/active` (`std_msgs/msg/Bool`, reliable/transient_local).
Enquanto não há missão, libera o OLED para o menu dos botões. Durante a
missão, reserva `/tmp/cbr_mission_face.lock` e anima normalmente. Ao encerrar
ou perder o publicador de atividade, libera a tela. Para exibir a carinha
continuamente, configure `show_menu_when_idle: false`; nesse modo o menu
permanece pausado enquanto a carinha reserva o OLED.

| `active_operation` | Expressão |
| --- | --- |
| `finish` | `comemorar`, com fogos de artifício |
| Demais operações de `config/face.yaml` | Rosto próprio com o mesmo nome da operação |
| vazio ou operação desconhecida | `neutro` |
| `state_known: false`, em qualquer operação | `triste` |

Todas as animações estão reunidas em [faces_preview.gif](docs/faces_preview.gif).
A navegação não desenha setas. O GIF é apenas uma prévia; o robô usa as rotinas Python.

Para regenerar a prévia sem conectar o OLED:

```bash
python3 src/cbr_work/base_hardware/tools/preview_faces.py
```

O gerador salva somente `faces_preview.gif`. Para gerar uma cópia temporária,
use `--output-dir /tmp/cbr_faces_preview`.

O rosto acompanha a operação informada pelo gerenciador, inclusive enquanto
aguarda a conclusão dessa operação. O tópico atual contém estado da carga e
operação ativa; não informa a velocidade real da base nem distingue sucesso
de cancelamento quando a operação fica vazia ao encerrar. Nessas condições o
rosto volta a `neutro` no modo contínuo. Perder o publicador também volta a
`neutro` nesse modo; o simples silêncio durante uma operação longa mantém
a expressão. No modo com menu, o fim da missão devolve a tela ao menu.

Barramento, endereço, FPS, tópico e intervalo de reconexão ficam em
`config/face.yaml` (padrão: I2C 0, endereço `0x3C`). Se a tela estiver ausente
ou falhar, somente o nó do OLED tenta reconectar a cada 5 segundos.

As expressões também são configuradas no mesmo YAML. Basta trocar o valor
ao lado da operação; os comentários explicam cada situação:

```yaml
    expressions:
      idle: dormindo
      disconnected: neutro
      unknown_state: triste
      unknown_operation: neutro
      operations:
        navigate: navigate
        pick: pick
        store: store
        place_on_table: place_on_table
```

Valores disponíveis: os 12 rostos de operação (`navigate`, `pick` etc.),
`piscar`, `piscadinha` e `comemorar`. Os nomes antigos `neutro`, `feliz`,
`triste`, `bravo`, `surpreso`, `dormindo`, `piscando` e `correndo` continuam
aceitos como aliases dos novos desenhos. Todos os rostos mantêm animação,
com piscadas e balanço suave. Os rostos comuns olham para frente na maior
parte do ciclo de 14 segundos, com olhadas laterais curtas.
Os movimentos específicos são:

| Expressão/operação | Olhar e animação |
| --- | --- |
| `analyze_scene` | Para baixo, varrendo os lados continuamente a cada 1,8 s |
| `pick` | ID do cubo em destaque à esquerda; garra desce até o cubo na mesa e o leva pelo alto |
| `place_on_table` | Garra traz o cubo de fora da tela até a mesa; pupilas seguem a garra até ela sair e depois o rosto comemora |
| `retrieve` | Cubo sobe pela direita, entrando por baixo e saindo pelo alto; pupilas acompanham |
| `store` | Mesmo rosto de `retrieve`, com cubo descendo pela direita, entrando por cima e saindo por baixo |
| `place_on_shelf` | Expressão de cuidado com a altura: uma sobrancelha erguida, olhos acompanhando a garra e boca pequena em O, sem suor. Garra sobe acima da prateleira e gira 90° ao avançar à direita em L; abre com folga sobre o apoio e o cubo cai até pousar. Retorna pelo mesmo caminho, desfazendo o giro antes de descer, com sorriso de alívio |
| `place_on_precision_table` | Mesa com cinco slots, com entrega no último à direita. Garra desce com o cubo alinhado, pausa acima da cavidade para conferir a mira e termina a descida com cuidado; sobrancelhas inclinadas para o centro, olhos semicerrados com pupilas visíveis, língua e suor, com piscadinha após o recuo |
| `place_in_container` | Garra entra com o cubo, solta acima da abertura e sobe enquanto ele cai; pupilas seguem o cubo |
| `stack` | Garra entra segurando o cubo de fora da tela e o apoia sobre o primeiro; pupilas seguem a garra |
| `organize_precision` | Sobrancelhas bravas e boca triste, mantendo os olhos semicerrados; rosto elevado, suor, sete slots e seis cubos trocando de lugar |
| `finish`, `comemorar` | Rosto de comemoração com foguetes, explosões e partículas no lugar das estrelas |

Em `retrieve` e `store`, o deslocamento do cubo por toda a altura dura 3,44 s,
começando e terminando completamente fora da tela. As línguas usam o desenho
original, acompanhando apenas o balanço do rosto.

Todos os cubos usam a velocidade média de referência do `stack`: aproximadamente
22,7 pixels por segundo. A duração é calculada pela distância percorrida.
No `stack`, o cubo móvel entra de fora da tela: percorre 49 pixels em 2,16 s.
No recipiente, a garra carrega o cubo por 1,81 s e para acima da borda;
depois de abrir, o cubo cai sozinho durante 0,79 s enquanto ela se recolhe.

As quatro cenas `pick`, `place_on_table`, `place_in_container` e `stack` têm
garra entrando e saindo sempre por cima. `stack` e `place_in_container` já
começam com a garra fechada segurando o cubo, ambos inteiramente acima da tela.
No recipiente, as pontas da garra nunca passam da abertura: o cubo é solto
acima dela e a queda acontece separadamente do recuo da garra.
Em `stack` e `place_on_table`, as pupilas acompanham a garra durante
a aproximação, o transporte e a subida vazia. Em `place_in_container`,
as pupilas acompanham o cubo, inclusive na queda livre após a soltura. Na mesa, os olhos ficam abertos até a garra
sair e então retomam a expressão feliz de comemoração.

`store` e `retrieve` continuam sem garra, com o cubo atravessando a tela
em 3,44 s e as pupilas acompanhando o cubo. `organize_precision` também
continua sem garra: um cubo se move para a vaga adjacente a cada 0,83 s
(0,71 s em movimento), sem sobrepor os seis cubos.

A navegação tem sequências rápidas, com transições
suaves de 0,25 segundo entre as poses:

- `navigate`: padrão → esquerda (1) → padrão → direita (2), trocando a cada
  0,70 segundo; ciclo completo de 2,8 segundos e olhar lateral mais acentuado.
- `place_on_table`: descida de 2,69 s até a mesa, seguida de transição de 0,25 s
  para a expressão feliz original, com olhos em arco e brilhos. O cubo permanece
  na mesa enquanto a garra abre e se recolhe; a comemoração começa após sua saída.
- `pick`: o cubo começa sobre a mesa e aguarda a garra descer e fechar.
  Depois sobe com ela durante 2,69 s até sair completamente pelo alto.

Olhos fechados ou apertados mantêm o movimento da face; `piscar` e `piscadinha` reabrem os olhos
periodicamente. Suor e brilhos também se movem quando presentes.
Um nome inválido gera uma mensagem com a chave incorreta e as opções aceitas.
Operações omitidas mantêm os padrões. `unknown_state` tem prioridade sobre
os demais rostos.

Após editar o arquivo, reinicie o launch para aplicar. Com `--symlink-install`,
o arquivo instalado aponta para o YAML de origem; em uma instalação sem
symlinks, recompile o pacote antes de reiniciar. A tabela acima mostra os
valores padrão; suas escolhas no YAML substituem esses valores.

Para testar apenas a tela, sem iniciar os motores:

```bash
colcon build --packages-select base_hardware --symlink-install
source install/setup.bash
ros2 run base_hardware mission_face_node --ros-args \
  --params-file "$(ros2 pkg prefix --share base_hardware)/config/face.yaml" \
  -p show_menu_when_idle:=false
```

Em outro terminal com o mesmo ambiente ROS, simule uma operação:

```bash
ros2 topic pub --rate 1 --qos-durability transient_local \
  /mission/state interfaces/msg/ManipulationState \
  '{state_known: true, active_operation: navigate}'
```

Para incluir o destino no teste, publique também em outro terminal:

```bash
ros2 topic pub --rate 1 --qos-durability transient_local \
  /mission/navigation_target std_msgs/msg/String '{data: WS_5}'
```

Use esse publicador de teste com o gerenciador de missão desligado, para
manter uma única origem do estado. A saída do nó limpa o display.
Para iniciar somente o driver, sem o rosto:

```bash
ros2 launch base_hardware driver.launch.py enable_face:=false
```
