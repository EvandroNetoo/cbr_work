# mission_manager

Executor por visitas das missões da RoboCup@Work. O pacote não controla motores
diretamente: ele compõe Nav2, alinhamento VL53 e as actions semânticas do pacote
`manipulation`.

## Falhas durante a missão

`operation_max_attempts: 2` em `config/mission_manager.yaml` permite uma nova
tentativa após falha de uma operação do executor. Vale para coleta, armazenamento
na carga, depósitos, percepção, busca e navegação. As buscas geométricas e os
recuos internos das actions continuam existindo dentro de cada tentativa.
Exceções inesperadas também entram neste tratamento; cancelamento do cliente
continua interrompendo a missão imediatamente.

Retiradas da carga usam `retrieve_max_attempts: 2` (total incluindo a primeira
tentativa), tanto nas visitas comuns quanto na organização PP. Antes de repetir,
o gerenciador confirma garra vazia e objeto no mesmo slot, prepara o braço na
pose de navegação e repete a operação, incluindo os recuos exigidos pela área.
Se a preparação falhar, essa tentativa é consumida sem executar a retirada.
Esgotar as tentativas de retirada interrompe a missão com `STEP_FAILED`, sem
abandonar o objeto, bloquear permanentemente seu slot, iniciar novas coletas ou
navegar para a próxima visita. O estado da carga permanece disponível para
recuperação; não há retomada automática após o encerramento da action.

Esgotadas as tentativas, o escalonador ignora as próximas tarefas daquele objeto
e as dependências de empilhamento. Por exemplo, falhar na coleta do cubo 1 remove
seu depósito na mesa 2, mas mantém o trabalho com outros cubos. Se a visita ficar
sem tarefas pendentes, ela só é mantida se a área de serviço ainda não tiver sido
visitada nesta missão. O histórico vale também nas rodadas de recuperação e é
reiniciado a cada missão. Visitas de navegação declaradas com `tasks: []` no plano
original são preservadas. Grupos são filtrados por cubo; um membro ignorado não passa a ser o apoio
da pilha. Rotas por cor preservam outra cópia da mesma tag em uma origem diferente.
O YAML original não é alterado: o descarte vale somente para a execução atual.

O inventário físico é preservado. Um cubo cujo depósito falhou pode
ficar na garra ou ocupar um compartimento; os próximos passos usam apenas a
capacidade disponível. A organização PP também descarta os objetivos dependentes
do cubo que falhou e pode usar alojamentos vazios como apoio temporário para os
demais cubos. Se não houver capacidade para uma tarefa, ela é ignorada e a rota
continua. Se a transferência já foi confirmada e o erro ocorreu no recolhimento
do braço, ela é contabilizada e não é repetida.

Falhar ao chegar ou alinhar em uma visita ignora suas tarefas e dependências, mas
mantém as visitas seguintes. Antes de ir ao `finish`, o executor revisita somente
as tarefas pendentes, na ordem original da rota. `mission_recovery_rounds: 1`
configura uma rodada adicional completa (0 desativa a rodada, mas mantém o bloqueio
do finish). Cada rodada renova as tentativas locais e as buscas; o inventário,
as coletas, as entregas confirmadas e os apoios das pilhas são preservados.
Falhas recuperadas deixam de contar como falhas da missão. Depósitos em fallback
continuam sendo falhas de destino e bloqueiam o finish: exigem um novo plano de
coleta para transportar o cubo ao destino correto.

Se ainda houver pendências ao esgotar as rodadas, o robô não vai ao `finish` e retorna
`STEP_FAILED`, com o primeiro passo que falhou e um resumo dos descartes em
`message`. `completed_steps` conta somente operações concluídas; os logs mostram
as tentativas e objetos ignorados. O servidor continua disponível.

Os movimentos também são suspensos com erro controlado em caso de carga
com efeito físico desconhecido ou action enviada sem término confirmado. Não é
seguro repetir uma coleta ou iniciar outro movimento nessas condições. O processo
ROS permanece ativo. Ao iniciar uma nova missão válida, o gerenciador limpa todo
o estado da execução anterior, inclusive carga retida/incerta, progresso,
observações, objetos abandonados e flags de actions sem término confirmado.
Cada missão começa do primeiro passo, assumindo garra e compartimentos vazios,
sem precisar reiniciar o nó. Esse reset é lógico: não movimenta nem descarrega
fisicamente o robô.
Falhas de inicialização/configuração, encerramento do ROS ou término externo do
processo não são falhas de tarefa recuperáveis por este mecanismo.

## Arquivos

- `config/arena.yaml`: poses fixas, alturas, tipos, alinhamento, recuo e
  recuperação de coleta;
- `config/plans/*.yaml`: visitas e tarefas flexíveis selecionadas por `plan_id`;
- `config/mission_manager.yaml`: nomes das actions, serviço/tópico de estado,
  compartimentos disponíveis, proteções do `FollowWall` e timeouts ROS.

As poses de `arena.yaml` devem ser calibradas para a arena antes da execução. O nó inicia
normalmente, mas um goal retorna `CONFIGURATION_ERROR` sem movimentar o robô se
a arena ou o plano não forem válidos.

Com `approach_departure_enabled: true`, na aproximação de uma área de serviço, o braço vai para o estado definido por
`apriltag_observation_state` na área, ou por
`apriltag_observation_state_default` quando não houver sobrescrita
(`PrepareManipulator.OBSERVATION`), ao mesmo tempo que o alinhamento `FollowWall`.
Nas fases de busca safety, com LED ligado ou desligado, o estado é escolhido por
`apriltag_safety_observation_state` na área, depois por
`apriltag_safety_observation_state_default` na raiz de `arena.yaml`. Se ambos
forem omitidos, usa o estado normal de observação da área. Os valores devem ser
nomes de estados MoveIt existentes, como `detect_apriltags` ou
`detect_apriltags_inclined`. Essa seleção vale tanto para a preparação do braço
quanto para as ações de percepção e manipulação durante o safety.

Na saída, vai para `home` (`PrepareManipulator.NAVIGATION`, conforme as poses de
transporte em `manipulation/config/cargo_slots.yaml`) em paralelo ao recuo.
O executor espera os dois resultados antes da próxima ação. A falha ou o timeout
de uma ação não cancela a outra: o erro só é reportado após ambas terminarem.
O cancelamento solicitado pelo cliente continua interrompendo as ações. O estado da carga precisa ser conhecido. O Nav2
continua viajando com o braço na pose de transporte.

Antes do depósito em prateleira, a base alinha com `FollowWall` mantendo a pose
atual do braço. No retorno à distância de observação, o braço vai para
o estado de observação configurado para a área em paralelo somente com
`table_mode: always`.

O padrão distribuído é `detect_apriltags`. O SRDF também oferece
`detect_apriltags_inclined`, com a garra mais inclinada, e a `SH_1`
seleciona explicitamente `detect_apriltags_shelf` no `arena.yaml`.

Guardar (`store`) e retirar (`retrieve`) dos slots também podem ocorrer enquanto
um `FollowWall` antecipa o próximo reposicionamento ou recuo de saída. A base só
é liberada pelo feedback `APPROACHING`, após a preparação segura do braço. Para
`table_mode: opposite_sides`, slot `left` permite deslocamento para a direita e
slot `right` para a esquerda. `always` permite ambos os lados e ajustes somente
frontais; `disabled` mantém a execução sequencial. O executor usa o deslocamento
efetivo após os limites laterais e o recuo de folga existentes. Sem destino
conhecido ou sem movimento além da tolerância, não inicia sobreposição.

O padrão vale para WS, SH e PP, em `arena.yaml`:

```yaml
async_motion_defaults:
  table_mode: opposite_sides  # disabled | opposite_sides | always
  approach_departure_enabled: true

service_areas:
  PP_67:
    # Acrescentar à configuração existente desta área:
    async_motion:
      table_mode: always
      approach_departure_enabled: false
```

Cada área pode sobrescrever apenas um campo e herdar o outro. A flag de
aproximação/recuo é independente do modo durante as tarefas: `disabled` com
flag `true` ainda permite aproximação e recuo em paralelo, enquanto `always`
com flag `false` mantém entrada e saída sequenciais. A flag também controla um
recuo antecipado durante a última transferência para a carga. Em movimentos
comuns de busca/alinhamento, a preparação para observação pode ocorrer junto
com a base no modo `always`; no modo de lados opostos, sem compartimento
associado à preparação, essa preparação permanece sequencial.

Na organização PP reativa, o store do cubo escolhido pode antecipar o
alinhamento à referência conhecida. Se a referência ainda não foi localizada,
pode antecipar o próximo ponto de busca, evitando posições onde ela já esteve
ausente. Assim, o robô pode armazenar enquanto anda para procurar o destino.
A escolha do ponto não o marca como analisado: a câmera só analisa depois que
as duas ações terminarem. O retrieve também recebe esse destino
quando ainda houver reposicionamento necessário. São usadas as posições das
referências, separadas das posições de objetos mesmo com IDs iguais. A análise
de ocupação ocorre depois que base e braço terminam, e o place ainda faz sua
verificação final antes da soltura.

O destino vem da próxima escolha viável: memória de cubo/suporte/contêiner,
próximo ponto de uma busca já iniciada ou recuo configurado para a próxima visita.
A saída antecipada não repete o recuo. Outra ação do braço e o Nav2 esperam os dois
resultados, e a carga só é atualizada pelo resultado físico confirmado da transferência.
Durante a sobreposição, a recuperação lateral automática fica desativada para
não inverter o sentido em direção ao slot. Paradas de proteção reconhecidas com
sensores e odometria válidos mantêm a base parada e permitem concluir a transferência;
o executor conserva a posição medida e registra destinos de busca bloqueados.
Uma saída parcial não é marcada como concluída. Falhas de comunicação, sensores
ou manipulação são reportadas após a outra ação terminar. Cada ação mantém seu
próprio timeout e suas proteções locais; o executor não cancela sua parceira.

## Formato de missão v2

A ordem de `visits` define a rota. Dentro de cada visita, a ordem de `tasks`
não determina a execução: o executor considera identificação, carga e viabilidade
de concluir todas as visitas restantes. Tags não solicitadas são ignoradas.

```yaml
schema_version: 2
plan_id: coleta_flexivel
finish: true
visits:
  - target: WS_1
    tasks:
      - {action: pick, tag_ids: [1, 2, 3]}
  - target: WS_2
    tasks:
      - {action: place_on_table, tag_ids: [1]}
      - {action: place_in_container, tag_ids: [2], container_color: red}
      - {action: pick, tag_ids: [4]}
  - target: WS_3
    tasks:
      - {action: place_on_table, tag_ids: [3, 4]}
```

IDs de visitas e tarefas são gerados automaticamente; não é necessário informar
`id`. A visita usa o local (`visit_WS_1`); a tarefa acrescenta ação e parâmetros
(`visit_WS_1_pick_1`, `visit_WS_2_place_in_container_2_red`,
`visit_WS_4_stack_4_5_on_14`). Visitas repetidas e colisões recebem sufixos
`_2`, `_3` etc. Os IDs aparecem no feedback e identificam falhas. IDs explícitos
continuam aceitos e precisam ser únicos. `plan_id` continua obrigatório para
selecionar a missão pela action ROS. `tasks: []` é
permitido para visitas de navegação. `initial_location` tem padrão `start` e
informa a localização física inicial. Se a primeira visita tiver esse mesmo
alvo e ele for uma área de serviço, o executor pula o Nav2 e inicia pelo
alinhamento com a bancada, seguido das tarefas. O robô deve estar fisicamente
nessa área, orientado para a bancada. As visitas seguintes e as tentativas de
recuperação continuam navegando normalmente.
`finish` tem padrão `false`; quando verdadeiro, navega ao ponto `finish` após
concluir as visitas. A arena permanece em `schema_version: 1`.

Coletas e entregas explícitas informam uma lista não vazia `tag_ids`, sem
repetições. Cada visita declara uma única task `pick` com todos os IDs a coletar.
O mesmo ID pode identificar cubos em áreas de serviço diferentes, como no plano
`cubos_1_2_3`. Eles podem ser transportados simultaneamente em slots diferentes
ou na garra. Cada entrega consome um cubo com o ID solicitado, independentemente
da área de origem; não é necessário entregar os cubos na ordem de coleta.
Entregas com a mesma ação e os mesmos parâmetros também devem ser agrupadas
na mesma lista. Fragmentar essas tarefas em várias entradas é rejeitado, mesmo
quando cada entrada contém um único ID. Entregas com cores, filtros ou referências
diferentes permanecem em tasks distintas. A sintaxe de organização PP com
`start_state`/`final_state` permanece disponível.
`pick, tag_ids: [1, 2]` representa duas coletas independentes;
a percepção e o escalonador decidem a ordem. O campo YAML `tag_id` foi removido.
Quando dois cubos aparecem juntos na mesma análise e têm a mesma prioridade de
acesso, o escalonador prefere coletar primeiro o que será entregue mais adiante,
deixando por último o que tem entrega na próxima visita de trabalho, para
transportá-lo na garra. Detecções acumuladas de análises diferentes não ativam
essa preferência. Entregas PP, que exigem armazenar e retirar o cubo, não recebem
essa preferência.
Entregas em mesa, prateleira e container também aceitam `possible_tag_ids`
acompanhado obrigatoriamente de `tag_color: red|blue`, em vez de `tag_ids`:

```yaml
- {action: pick, tag_ids: [1, 2]}
# Na visita de destino:
- {action: place_in_container, possible_tag_ids: [1, 2], tag_color: blue, container_color: blue}
- {action: place_on_table, possible_tag_ids: [1, 2], tag_color: red}
```

Cada entrega condicional aplica-se a todos os candidatos da cor solicitada.
Candidatos da outra cor são ignorados; nenhum candidato correspondente significa
nenhuma entrega nessa tarefa. A cor do container é independente da cor do cubo.
A missão não declara as cores dos cubos: `tag_color` é um filtro da ação.
A cor observada é armazenada por área de coleta e ID durante a missão, inclusive após coleta,
armazenamento, entrega e mudança de área. UNKNOWN e observações conflitantes
posteriores não substituem uma cor já definida. A memória é limpa na próxima missão.
Cubos com o mesmo ID em áreas diferentes mantêm cores independentes na garra e
nos slots. Use `possible_tag_ids: [3]` (sem repetir o ID) para entregar os cubos
de ID 3 que correspondem a `tag_color`, independentemente da origem.

Antes de coletar uma tag usada em qualquer `possible_tag_ids`, o robô exige
RED ou BLUE. Se a cor for UNKNOWN, alinha a base à tag e observa novamente.
Se a tag já estiver alinhada e continuar UNKNOWN, sorteia RED ou BLUE e guarda
o resultado. Tags sem uso em `possible_tag_ids` não exigem confirmação nem
alinhamento por cor. Falha de alinhamento ou ausência da tag não autoriza o sorteio.

A validação antes de iniciar a missão verifica listas, cores, campos exclusivos,
coletas dos candidatos e viabilidade da rota/carga. Como as cores reais ainda não
são conhecidas, a busca inicial considera atribuições possíveis e consistentes;
a execução recalcula a viabilidade conforme aprende as cores. Uma distribuição
real sem entregas compatíveis bloqueia a missão. A contagem inicial de passos é
um limite superior, pois candidatos de outra cor não geram manipulação.
`place_on_precision_table` exige um único elemento em `tag_ids` por referência.

 As entregas disponíveis são
`place_on_table`, `place_in_container` (`container_color: red|blue`),
`place_on_shelf` e `stack`. Empilhamentos (`stack`) exigem uma workstation
(`type: WS`), indicada por `stacking_areas` no arquivo de equipe. Ela usa a altura, o alinhamento,
o recuo e a recuperação configurados para a área. Uma pilha sem ordem fixa
é declarada em uma visita a essa área assim:

```yaml
- target: WS_4
  tasks:
    - action: stack
      support_tag_id: 14
      tag_ids: [4, 5]
```

Qualquer membro pode ser o primeiro sobre 14. O próximo é colocado sobre o
último objeto depositado e confirmado. O suporte deve estar na visita e livre
para receber o objeto; não pode pertencer ao próprio grupo.

`store` e `retrieve` são automáticos e não são aceitos no YAML. A carga começa
vazia. O primeiro compartimento livre segue a ordem de `cargo_slot_ids`.
Na saída de uma visita, a garra fica vazia ou leva um objeto que será entregue
na próxima visita com tarefas. Visitas com `tasks: []` mantêm a navegação e
o alinhamento, mas permitem passar com esse objeto na garra, sem exigir
armazenamento adicional. No exemplo, a tag 3 viaja armazenada; não pode ser a última
coleta quando isso deixaria a garra bloqueada. A missão termina sem carga pendente.

Quando não há uma tarefa identificada disponível nem uma cena já analisada
na posição atual, o executor prepara a câmera com garra vazia e observa tags e
contêineres por dois segundos em `/vision/analyze_scene` (parâmetro `vision_action`). Prioriza entrega já na garra, identificação na posição atual,
memória com menor deslocamento lateral e IDs para desempate. Na ausência de
candidatos identificados, busca pelos pontos existentes e escolhe novamente a
cada observação. Não completa a busca de uma tag ausente antes de considerar
as outras. A memória conserva as posições das demais tags; só a tag coletada
é removida. Históricos são separados por área, posição e iluminação.

O Mission Manager calcula `apriltag_max_depth_m` somando a distância frontal
atual da mesa a `apriltag_table_distance_margin_cm` (20 cm por padrão) e envia
esse limite a cada action que pode analisar AprilTags. Por exemplo, a 4 cm da
mesa o alcance válido é 24 cm; a 20 cm, é 40 cm. O Vision aplica o limite antes
de escolher a melhor pose por ID, acumular votos de cor e gerar o debug.

Em visitas com `place_in_container`, a observação solicita o detector HSV de
containers também em áreas PP; a classificação de referências PP permanece
ativa e independente. Organização de alojamentos PP continua usando AprilTags.
Se o próximo objeto já está na carga e seu container ainda não foi observado,
o executor o recupera e deixa `place_in_container` procurar o destino com HSV.
Não percorre posições de AprilTags antes de iniciar essa busca. A busca de tags
só ocorre quando há uma coleta, suporte de pilha ou referência PP pendente,
inclusive na antecipação de movimento durante `store`. Uma observação parcial
invalida apenas memórias do detector que efetivamente foi solicitado.

A detecção da análise explícita autoriza uma única coleta direta, imediatamente
após essa análise. O servidor `manipulation` valida o alcance pelo
`profiles.yaml` antes de planejar a pegada. Se a tag estiver alcançável, a coleta
usa essa detecção sem alinhar a base nem capturar novamente quando
`pickup_recovery.always_align_before_pick_and_container_place` está desativada. Com a flag ativa,
tenta alinhar e analisa novamente antes da coleta. Se estiver fora do
alcance, a recuperação alinha a base e solicita uma nova detecção.

Uma coleta, transferência, depósito, navegação ou reposicionamento consome essa
autorização. Voltar ao mesmo ponto não a renova. Sem essa autorização, uma tag
memorizada orienta o robô ao alinhamento configurado, e `PickObject` analisa
novamente a cena nessa posição antes de pegar. O ponto onde a tag foi vista
não é usado como destino de alinhamento.

O feedback mantém o contrato de `ExecuteMission`: `total_steps` inclui uma
navegação por visita, cada tarefa, cada objeto de uma pilha e o `finish` opcional.
Transferências internas não aumentam esse total. Seus erros apontam a tarefa
que motivou a transferência. Entregas mostram o destino efetivo no feedback;
`_delivery_outcomes` registra tarefa, tag, área, ação solicitada e efetiva, cor
do contêiner e suporte quando aplicáveis.

Planos v1 são rejeitados com orientação de migração. Os exemplos válidos foram
migrados pelos passos ativos, preservando visitas repetidas, tags e destinos.
Exemplos inconsistentes não são instalados como planos executáveis. O advanced tem uma versão
v2 executável em `config/plans/advanced_transportation_test_i.yaml`, com a pilha
de 4 e 5 sobre 14 na WS_5 e a entrega de 3 na WS_1. `simples` não está entre
os planos instalados porque não declarava a origem da carga.

## Navegação

Para uma service area, `navigate` executa:

```text
PrepareManipulator(NAVIGATION) → NavigateToPose → FollowWall(travel=0)
```

Ao sair de uma service area para outro destino, o fluxo começa com:

```text
FollowWall(departure, travel=destino-atual) → PrepareManipulator(NAVIGATION) → NavigateToPose
```

Para `start` e `finish`, o alinhamento de chegada é omitido. Os blocos
`alignment` e `departure` de uma service area sobrescrevem parcialmente
`alignment_defaults` e `departure_defaults`, respectivamente.
`departure.lateral_position_mm` é uma coordenada absoluta relativa ao centro
registrado na chegada à mesa. Com o padrão `0`, o robô retorna a esse centro
enquanto se afasta da superfície no mesmo goal `FollowWall`.
`departure.max_alignment_error_mm` e
`departure.alignment_recovery_distance_mm` configuram a recuperação de
alinhamento desse retorno lateral. `departure.minimum_lateral_clearance_mm`
define a folga mínima para obstáculos no lado do movimento. Os três campos
podem ser sobrescritos em cada área; quando omitidos, são usados os parâmetros
globais `follow_wall.*` (considerando também os respectivos `departure_defaults`).
Para a folga lateral, `service_areas.<mesa>.minimum_lateral_clearance_mm`
sobrescreve `follow_wall.minimum_lateral_clearance_mm` nos movimentos dessa
mesa. Use um inteiro não negativo em milímetros; `0` desativa a proteção.
Se omitido, mantém o global. Na saída, `departure.minimum_lateral_clearance_mm`
(inclusive herdado de `departure_defaults`) tem prioridade sobre o valor da mesa.
Para desativar também na saída, configure `departure.minimum_lateral_clearance_mm: 0`.
Se o recuo não precisar de deslocamento lateral, ambos são enviados como `0`,
pois a recuperação é uma manobra ao longo da parede.

Os limites `follow_wall.max_alignment_error_mm` e
`follow_wall.alignment_recovery_distance_mm` do `mission_manager.yaml` são
usados nos demais goals com deslocamento lateral.
`follow_wall.alignment_error_ignore_sec` define por quantos segundos, após a
primeira leitura VL53 válida, o limite de desalinhamento fica suspenso nesses
goals; o valor no YAML fornecido é 1,0 s (2,0 s no padrão do nó).
Cada mesa pode sobrescrever essa janela com
`service_areas.<mesa>.alignment_error_ignore_sec` no `arena.yaml`. O valor
deve ser finito e não negativo; `0` aplica o limite imediatamente. Se omitido,
usa o parâmetro global. A janela da mesa vale para todos os seus movimentos
laterais, inclusive busca, reposicionamento e saída.
Durante o alinhamento frontal de chegada, os três
campos são enviados como `0`; no recuo de uma mesa, os limites do bloco
`departure` são usados quando houver retorno lateral, com a janela
configurada para a mesa ou, quando omitida, no mission manager. Aborto
durante o percurso lateral por desalinhamento, conclusão da
recuperação ou obstáculo na folga lateral mínima é registrado como aviso e o
fluxo da missão continua usando o deslocamento efetivamente medido. Quando a
folga lateral bloqueia um goal que também corrige a distância frontal, o
`FollowWall` mantém somente `linear.x` até estabilizar na distância solicitada
e então devolve o resultado parcial. Timeout, falha de sensores, odometria
inválida e comunicação continuam encerrando a missão.

## Áreas de serviço e prateleira (SH)

Câmera e LED são ativados na chegada a qualquer área `WS`, `SH` ou `PP`,
antes do alinhamento. Também são ativados se `initial_location` for uma área
de serviço. São desligados antes do recuo de saída e ao encerrar a missão,
inclusive em cancelamento ou falha.

Na SH, `pick` usa o mesmo fluxo AprilTag, busca lateral e recuperação da WS,
com o `height_cm` da área de coleta. O depósito alto usa explicitamente
`action: place_on_shelf` no plano: move o braço para a pose fixa configurada,
abre a garra e retorna diretamente à pose de observação da prateleira. O tipo `SH` não troca a ação do plano
automaticamente, e `height_cm` não define a altura desse depósito.

O plano `example_shelf` demonstra coleta e depósito na `SH_1`. Os valores de
`SH_1` em `config/arena.yaml` e as juntas de `place_on_shelf_high` no arquivo
`so_arm_101_moveit_config/config/so_arm_101.srdf` são **fictícios** e devem ser
substituídos pela calibração antes de executar no robô. O perfil `shelf` de
`manipulation/config/profiles.yaml` já aponta para essa pose e está habilitado.

O bloco `departure` também aceita `backward_distance_mm` (padrão global: `0`,
desativado) e `backward_max_speed_m_s` (padrão: `0.370` m/s, velocidade máxima
configurada da base). Após confirmar a distância e a posição lateral do
FollowWall e concluir a eventual correção de folga lateral, o robô recua essa
distância adicional usando `run_base_linear`, a mesma função de movimento
reto da SH, com odometria recente e parada ao cancelar ou falhar. A velocidade
é um limite máximo; a função reduz a velocidade perto do destino.
Cada mesa pode sobrescrever os dois campos em `service_areas.<id>.departure`.
Em `arena.yaml`, todas as áreas de `height_cm: 5` usam `distance_mm: 100`
e `backward_distance_mm: 100`; as demais herdam o recuo extra desativado.
O tópico e o frame dos comandos são configurados por `base_motion.cmd_vel_topic`
e `base_motion.command_frame` em `mission_manager.yaml`.

## Folga lateral na saída da área

Após o recuo para `departure.lateral_position_mm` (centro: `0`), o resultado
do FollowWall fornece as folgas do LiDAR medidas desde o footprint.
`departure_defaults.lateral_retreat_threshold_mm` define o limite que aciona
a correção; `lateral_retreat_distance_mm` define o percurso para o lado
oposto ao obstáculo. Os valores iniciais são 100 mm e 50 mm. Cada área pode
sobrescrever esses campos em `departure`; qualquer um como `0` desativa a
regra (também é o padrão para arquivos antigos que não incluem os campos).

A correção executa um único FollowWall mantendo a distância frontal medida
após o recuo, antes de liberar o Nav2. Não retorna ao centro depois disso.
Sem obstáculos detectados, não há correção. Scan desatualizado, ambos os
lados abaixo do limite, posição lateral fora dos limites ou falha na
correção bloqueiam a saída. Com a regra ativa, uma parada de proteção
durante o recuo também impede iniciar a navegação.

Após a tentativa física de pick na SH, o gerenciador compara a odometria
antes e depois da action e projeta o deslocamento no eixo frontal inicial da
base. Esse deslocamento atualiza a distância estimada da parede, inclusive
quando a tentativa falha ou é interrompida. Assim, o recuo lateral seguinte
usa a estimativa após o pick. Sem odometria recente nos dois momentos, a
distância passa a ser desconhecida e não pode autorizar esse recuo.

## Recuo lateral antes de acessar o slot

Cada resultado do `FollowWall` inclui a folga lateral do LiDAR para os lados
esquerdo e direito, medida desde o footprint. `has_fresh_lateral_scan` indica
se houve um scan recente; os campos `has_valid_*_lateral_clearance` indicam
se foi detectado obstáculo no respectivo lado. Sem obstáculo no alcance, o
campo desse lado fica inválido e o recuo não é necessário.

Antes de `StoreObject`, o mission manager compara a folga do LiDAR no lado
do compartimento (`left` ou `right`) com
`deposit_lateral_retreat.threshold_mm`, somente quando o último deslocamento
lateral foi na direção desse compartimento. Se a folga for menor, envia um
novo `FollowWall` no sentido oposto com percurso
`deposit_lateral_retreat.distance_mm`. O armazenamento só começa depois de
completar o recuo. Uma leitura obsoleta ou um limite de posição que impeça o
recuo bloqueia o armazenamento. Os valores são definidos em
`config/mission_manager.yaml`; configurar qualquer um como `0` desativa a
regra.
Antes de `RetrieveObject`, a mesma verificação usa a folga no lado do slot
fornecida pelo último alinhamento, mesmo sem deslocamento lateral prévio ou
quando o último deslocamento foi para o outro lado. Se estiver abaixo do
mesmo limite, a base se afasta do lado do slot pelo mesmo percurso configurado
antes de o braço retirar o cubo. Uma leitura obsoleta, um limite de posição
que impeça o recuo completo ou uma falha no movimento bloqueia a retirada.
Essa verificação não se aplica a depósitos em mesa, contêiner ou prateleira,
nem ao empilhamento.

## Recuperação de coleta fora do alcance

No `stack`, o gerenciador pede uma detecção da tag de apoio antes de qualquer
soltura. Quando ela é encontrada, tenta alinhar a base com os alvos
`pickup_recovery.stack_preferred_tag_x_m` e `stack_preferred_tag_y_m` de
`config/arena.yaml`, independentemente dos alvos da coleta em SH. São posições
da tag no referencial do braço, em metros; os limites de movimento e as
tolerâncias continuam usando `pickup_recovery`. O alinhamento é tentado mesmo
com `pickup_recovery.enabled: false`, que apenas desativa a busca de tags.
Depois, o stack detecta novamente a tag e realiza o depósito.

Após depositar o primeiro cubo da pilha, uma nova análise de AprilTags compara
a distância XY entre a tag do cubo e a tag de suporte. Em
`config/mission_manager.yaml`, `stack_first_placement.max_distance_xy_m` define
o limite em metros (padrão: 0,05 m). Acima dele, o gerenciador recolhe o mesmo
cubo e deposita novamente sobre o suporte original, verificando o resultado.
`stack_first_placement.max_retries` limita esses redepósitos (padrão: 2).
Se continuar longe, o passo falha e a pose incorreta deixa de ser usada como
referência. A altura Z não entra nessa comparação. Se o suporte estiver oculto,
usa-se sua última detecção na mesma posição da base; sem essa referência,
a verificação falha. Se a tag do cubo depositado não aparecer na nova cena,
o fluxo continua com a pose anterior e o offset Z já configurado para o próximo
cubo. Os demais cubos da pilha não passam por essa verificação.

Empilhamentos seguintes na mesma pilha reutilizam esse alinhamento quando a
base permanece na mesma posição, inclusive com `retrieve`/`store` entre eles.
O apoio pode ser o cubo recém-depositado ou uma tag já pertencente à pilha.
Navegação, reposicionamento da base, coleta, outro tipo de depósito, mudança
de pilha ou uma nova missão exigem um novo alinhamento. Uma tentativa limitada
pelas tolerâncias ou proteções segue a mesma regra do pick em SH: o alvo exato
não precisa ser alcançado para prosseguir. Uma falha de comunicação ou estado
físico incerto interrompe a operação.

Antes de qualquer depósito em uma área `SH`, o gerenciador executa `FollowWall`
para confirmar a distância frontal do VL53, mantendo a pose atual do braço.
A ação de depósito começa após esse alinhamento, sem preparação em `home`.
`shelf_place_alignment_defaults` define o padrão de 40 mm, tolerância de 5 mm
e timeout de 10 s. Cada SH pode sobrescrever apenas os campos desejados em
`service_areas.<id>.shelf_place_alignment`, por exemplo `distance_mm: 80`.
Essa distância é independente do alinhamento de chegada e da centralização
da AprilTag. O alinhamento preserva a posição lateral e uma falha impede
o envio da ação de depósito.

Áreas `SH` selecionam automaticamente `shelf_front`. Antes de pegar, uma
detecção solicita uma tentativa de alinhamento para
`pickup_recovery.shelf_preferred_tag_x_m/y_m`, mesmo com a tag já alcançável
e mesmo com `pickup_recovery.enabled: false`. Esse flag controla a recuperação
opcional e a busca, não a tentativa inicial da SH. A base respeita os
limites de parede e percurso existentes. Se já centralizada, não se move,
e reutiliza a detecção se a posição permanece a mesma. Depois de um
deslocamento, detecta novamente para atualizar o alvo. A posição alcançada é aceita mesmo fora das tolerâncias ou sem deslocamento. A nova
pose detectada segue ao MoveIt sem exigir centralização exata. WS e PP usam
`tabletop`.

No depósito na PP, cubos coletados em SH selecionam automaticamente
`PlaceOnPrecisionTable.use_front_place`. A origem acompanha o cubo ao guardar e
retirar da carga. A calibração de soltura fica em
`manipulation/config/profiles.yaml`, no perfil `placements.precision_table_front`.
O alinhamento da tag de referência usa parâmetros independentes em
`pickup_recovery` de `config/arena.yaml` (também sobrescrevíveis por área):
`precision_front_preferred_tag_x_m/y_m`, `precision_front_wall_tolerance_mm`,
`precision_front_travel_tolerance_mm` e `precision_front_timeout_s`.
Os alvos XY são medidos no referencial do braço. Limites de parede/percurso e
busca continuam sendo os da área. Após soltar, não há recuo da base: o braço
retorna à observação padrão e segue a análise, a verificação de encaixe e as
correções habituais da PP. Cubos de outras origens usam o depósito superior.

Cada resultado de `PickObject`, bem-sucedido ou não, inclui todas as AprilTags
observadas enquanto a base permaneceu parada. O mission manager associa cada
detecção à distância atual da parede e a uma coordenada lateral, cuja origem é
o alinhamento de chegada à área. A memória é separada por área e permanece
válida durante toda a missão, inclusive depois de navegar para outra área.

Quando o filtro de alcance bloqueia a AprilTag, ou o MoveIt devolve o código
`99999` antes de fechar a garra, o resultado também inclui a pose específica
usada para recuperar a coleta. Se `pickup_recovery.enabled` estiver ativo, o
mission manager:

```text
PrepareManipulator(OBSERVATION) → FollowWall → PickObject (nova detecção)
```

O alvo do `FollowWall` é calculado a partir da última distância VL53 válida:

```text
travel_mm = 1000 * (preferred_tag_x_m - tag_x_m)
wall_mm = current_wall_mm + 1000 * (tag_y_m - preferred_tag_y_m)
```

`wall_mm` é limitado por `minimum_wall_distance_mm` e
`maximum_wall_distance_mm`. O destino lateral absoluto é limitado por
`minimum_lateral_position_mm` e `maximum_lateral_position_mm`, relativos à
posição `0`. Assim, se a centralização desejada ultrapassar uma extremidade, o
robô avança somente até o limite e repete a detecção nessa posição.
Deslocamento lateral positivo significa direita e negativo significa esquerda.

O deslocamento realmente medido pela action é acumulado na coordenada lateral,
em vez do valor comandado. Para uma tag vista anteriormente, o destino salvo é
convertido novamente em um deslocamento relativo à posição atual.

Para uma tag com posição salva, o robô vai ao alinhamento configurado e
obtém uma detecção nova, salvo a coleta direta imediatamente após a análise
explícita descrita acima. Se uma captura necessária após reposicionamento não
localizar a tag, a seleção considera outras tarefas identificadas antes de
continuar a busca. Uma tag desconhecida é procurada nos pontos ainda não
observados. As posições são coordenadas absolutas em milímetros, configuradas em
`pickup_recovery.search_positions_mm`; o padrão da arena é `[0, 325, -325]`.
Cada entrada de `service_areas` também aceita `pickup_recovery` com apenas os
campos que deseja substituir e `table_place_search_positions_mm` com uma lista
própria. Campos omitidos de `pickup_recovery` herdam os valores globais; listas
locais substituem a lista inteira. As posições efetivas são validadas contra
os limites laterais da própria área, inclusive quando a lista é herdada.

`pickup_recovery.always_align_before_pick_and_container_place: true` exige uma tentativa de
alinhamento ao cubo detectado antes de confirmar sua cor ou coletá-lo, mesmo
com `enabled: false`. Depois da tentativa, uma nova análise fornece a pose
para a coleta. Se o cubo não aparecer, segue o fluxo normal de seleção/busca,
sem falha específica de alinhamento. Usa os alvos `preferred_tag_x_m/y_m`
(na SH, `shelf_preferred_tag_x_m/y_m`) e os limites existentes. A flag está
ativa na arena fornecida; se omitida, o padrão é `false`. Cada área pode
sobrescrevê-la em `service_areas.<id>.pickup_recovery.always_align_before_pick_and_container_place`.

A mesma flag também força o alinhamento antes de `place_in_container`:
com o cubo na garra, observa o contêiner da cor solicitada, centraliza a base
usando o centro detectado e chama o depósito, que faz uma nova análise antes
de soltar. Se o contêiner desaparecer, mantém o cubo e continua a busca normal;
ao esgotá-la, aplica o fallback existente. A centralização usa a correção
lateral e os limites já usados pela memória de contêineres. Os demais tipos
de depósito não são afetados.

```yaml
service_areas:
  WS_3:
    # ... pose, height_cm, type e demais parâmetros da área ...
    pickup_recovery:
      always_align_before_pick_and_container_place: false
      search_positions_mm: [0, -160, 160]
      max_reposition_attempts: 2
    table_place_search_positions_mm: [0, 160, -160]
```

Após esgotar a busca padrão, coleta e empilhamento tentam
`pickup_recovery.safety_search_positions_mm` à distância de parede
`pickup_recovery.safety_search_distance_mm`. Primeiro a varredura usa LED ligado;
se o alvo continuar ausente, repete os pontos configurados com LED apagado. O serviço
`/vision/hold_led_off` impede que cada análise religue o LED durante essa fase.
O LED volta a ligar ao terminar a busca, inclusive em falha ou cancelamento.
`safety_search_led_on_enabled` e `safety_search_led_off_enabled` habilitam cada
fase independentemente. Com ambas habilitadas, a fase iluminada ocorre primeiro;
com ambas desabilitadas, nenhuma varredura extra é executada. Uma lista de
segurança vazia também desativa as duas varreduras extras.

O histórico de segurança separa área, alinhamento, iluminação e detector.
Se X foi encontrado após quatro pontos de segurança iluminados, a busca de Y
que ainda não foi observado visita apenas os três pontos iluminados restantes,
seguindo para a varredura apagada se necessário. Todas as tags e contêineres
observados nessas fases continuam atualizando suas posições na memória.
Tentativas de movimento sem observação não contam como análise para outro passo.

Todas as buscas seguem a ordem das listas configuradas, sem reordenar pela
distância à posição atual: `search_positions_mm`, `safety_search_positions_mm`
e `table_place_search_positions_mm`. Isso também vale para PP e para a
antecipação do movimento durante o uso da carga. Pontos já examinados ou
bloqueados continuam sendo ignorados.

Todas as posições de busca precisam estar dentro dos limites laterais.
Cada destino é marcado como tentado depois que o movimento termina, inclusive
quando `FollowWall` é interrompida por uma proteção tolerada. Se a proteção
impedir alcançar um destino lateral configurado, ele também é registrado como
bloqueado para as buscas de AprilTag e contêiner na mesma área. Esse registro
não afirma que o destino foi observado pela câmera: as observações de cada
detector continuam separadas, e a posição física usa somente o deslocamento
medido. Assim, a busca não volta a selecionar o extremo bloqueado. Nas buscas
laterais consecutivas, parar por diferença entre sensores (borda da mesa),
concluir o recuo de recuperação ou atingir a folga mínima da parede lateral
também dispensa os próximos pontos no mesmo sentido. O sentido considerado é o
solicitado antes da proteção, mesmo se a recuperação recuar o robô. A regra vale
para buscas de coleta, depósito, segurança e PP; um novo movimento, outra área
ou uma busca em outra distância frontal permite avaliar novamente esse lado.
Em cada posição, todas as outras tags encontradas também atualizam a memória.
Uma tag coletada é removida, sem apagar as demais observações. Se a próxima tag
não apareceu na última análise e a base continua na mesma posição, essa análise
não é repetida: o robô segue diretamente para o primeiro ponto de busca ainda
não examinado na ordem da lista configurada. Um ponto fixo só é marcado como
examinado quando a distância da parede também corresponde à distância de
observação da área.

Os mesmos snapshots guardam containers por área e cor, assumindo nesta primeira
versão no máximo um container de cada cor por área. A memória preserva a
melhor observação completa e estável recebida durante a missão. Antes de um
`place_in_container`, ela alinha lateralmente a base ao centro detectado do
container, somando à posição de observação o deslocamento calculado pela visão
e respeitando os limites laterais da área. A distância de observação da parede
é mantida. O movimento antecipado durante o acesso ao slot usa o mesmo destino;
a action sempre executa uma nova detecção antes de mover o braço. Trocar de
área não apaga observações das áreas anteriores.

## Recuperação de depósito

O passo `place_on_table` usa as posições de
`table_place_search_positions_mm`; na arena padrão são
`[0, 160, 325, -160, -325]`. Se o campo não for definido, usa as posições
de `pickup_recovery.search_positions_mm`. `place_in_container` continua usando
`pickup_recovery.search_positions_mm`. Se a visão não encontrar espaço livre
ou o contêiner solicitado, ou se a manipulação falhar antes de abrir a
garra, o mission manager mantém o objeto na garra, move a base para a posição
ainda não examinada na ordem da lista e repete a action semântica.
`place_in_container` reutiliza também as posições em que uma análise anterior
da missão já procurou containers e exclui destinos bloqueados durante a busca
de AprilTag. Se a cor solicitada não apareceu na última observação da posição
atual, não repete a mesma detecção. `place_on_table` mantém seu conjunto de
busca independente.

Contêiner, espaço livre, apoio de pilha e referência PP também usam as duas
varreduras de segurança antes de esgotar a busca de depósito. As varreduras de
segurança são renovadas para cada cubo, pois a ocupação e a visibilidade podem
mudar. São examinados os pontos configurados da área atual; o fallback não
inicia uma busca por outras áreas da arena.

Depois de examinar as posições padrão e de segurança sem encontrar um destino,
inclusive quando falta o apoio de `stack` ou a referência de
`place_on_precision_table`, o gerenciador chama
`PlaceOnTable` em modo de fallback. Nesse modo, a percepção é ignorada e a
posição padrão `x=0`, `y=-0,20` é usada com a altura, o offset do TCP, a
orientação preferencial e as restrições normais do perfil `table`. Se uma action
confirmar que a garra já foi aberta no destino e falhar somente no recuo ou no
retorno do braço, o efeito é aceito e o fluxo normal continua sem tentar
depositar o mesmo objeto outra vez. O resultado registra `place_on_table_fallback`
como ação efetiva. No empilhamento, o cubo colocado no fallback passa a ser o
novo apoio do grupo. Sua pose de soltura confirmada é guardada para que o próximo
cubo possa usar `missing_tag_offset_xyz` se a tag desse apoio não aparecer.
Essa pose só é enviada quando a base está na mesma área e posição registradas;
se houve deslocamento, o gerenciador pode retornar ao ponto memorizado antes
de reutilizá-la. O fallback não confirma a ocupação do alojamento PP solicitado.
Na organização PP reativa,
uma referência ausente após a busca também provoca a retirada do cubo da carga
e sua entrega no fallback, liberando capacidade para os demais objetivos.
Esses objetivos de pilha/PP não cumpridos entram no resumo de falhas, enquanto a
missão segue com as tarefas executáveis. Se o próprio fallback falhar, aplicam-se
as tentativas e o tratamento de carga retida existentes.
Resultado com efeito físico incerto continua
interrompendo a missão por segurança.

## Execução

### Gerar um plano a partir do Commander

As áreas usam os IDs do YAML de equipe: `SH_1`, `WS_1` a `WS_5` e `PP`.
A WS_4 hospeda a zona de empilhamento na metaarena local. As áreas adicionais são `PP_67` e `WS_67`. Poses e calibrações são
mantidas; atualize também arquivos externos que ainda usem os nomes antigos.

Compile e carregue o workspace:

```bash
colcon build --packages-select mission_manager --symlink-install
source install/setup.bash
```

O `generate_plan` inicia automaticamente `mission_planner.launch.py`, espera o
planner ficar ativo, gera o YAML e encerra os processos que iniciou, inclusive
em caso de erro ou Ctrl+C. Não é necessário abrir dois terminais. Se já houver
um planner de missão ativo, ele será reutilizado e permanecerá ativo ao final.
Invocações locais simultâneas são serializadas para evitar encerrar um planner
enquanto outro gerador o utiliza. Logs do launch ficam em `/tmp/mission_planner_*.log`;
erros de inicialização informam o caminho do log.

O planner carrega o mapa local e a máscara keepout em `/mission_planning`, com
`StaticLayer`, `InflationLayer` e `KeepoutFilter`. Não assina lidar nem depende
de localização ou do Nav2 do Raspberry. Seu TF usa tópicos próprios e uma pose
fixa em `start`, necessária apenas para iniciar o costmap. Não inicia controller,
BT navigator nem publica comandos de movimento. A navegação real do robô mantém
seus próprios nós, TF, sensores, costmaps e parâmetros, sem alterações.
Dimensões da base, padding, inflação e parâmetros do plugin usados nessa
estimativa ficam em `config/mission_planner.yaml`; ajustes nesse arquivo afetam
somente a geração de missões. Mantenha-os compatíveis com o robô ao recalibrar
essas dimensões.

Gere a missão a partir do arquivo `*_equipe.yaml` exportado
pelo `src/atwork_commander` (contrato de equipe v3):

```bash
ros2 run mission_manager generate_plan \
  --task ~/Downloads/ATT2_seed42_equipe.yaml \
  --objective visits_then_distance \
  --output src/cbr_work/mission_manager/config/plans/att2_otimizado.yaml
```

Todas as áreas de `active_service_areas` são visitas obrigatórias, mesmo sem
coleta ou entrega. A busca escolhe sua posição junto com os transportes, usando
as distâncias direcionadas do Nav2; elas podem entrar antes, entre ou depois das
manipulações. Uma área sem trabalho aparece no YAML apenas como `- target: WS_3`,
sem `tasks`. Use `--objective distance` para minimizar a distância total; os
objetivos `visits` e `visits_then_distance` priorizam o número de visitas e usam
a distância como desempate. Se uma área obrigatória for inacessível ou a busca
atingir o limite, nenhum plano parcial é gravado.

`--arena` usa o `config/arena.yaml` instalado do `mission_manager`. `--map`
usa o `maps/arena.yaml` instalado do `bringup`. O launch automático usa a máscara
`<nome_do_mapa>_keepout.yaml` da mesma pasta por padrão; uma máscara ausente
causa erro. `--keepout-mask` e `--planner-params` permitem escolher a máscara e
o YAML de parâmetros. Esses arquivos, o mapa e a arena são passados ao launch.
Para outro mapa:

```bash
ros2 run mission_manager generate_plan \
  --task ~/Downloads/FINAL_seed42_equipe.yaml \
  --arena src/cbr_work/mission_manager/config/arena.yaml \
  --map src/cbr_work/bringup/maps/arena2.yaml \
  --keepout-mask src/cbr_work/bringup/maps/arena2_keepout.yaml \
  --objective distance \
  --output /tmp/final_otimizado.yaml
```

Para gerenciar o launch manualmente ou usar um planner remoto, inicie
`ros2 launch mission_manager mission_planner.launch.py` separadamente e passe
`--external-planner` ao CLI. Essa opção nunca inicia nem encerra o planner.

O mapa informado precisa ser o mesmo já carregado no map server. O CLI compara
o mapa local (geometria e células da imagem) com a resposta ROS de
`/mission_planning/map_server/map` (`nav_msgs/srv/GetMap`). A geração pode rodar
inteiramente no PC, inclusive sem o robô conectado. Também é possível iniciar
esse planner separado em outra máquina, desde que os endpoints de
`/mission_planning` estejam acessíveis no grafo ROS 2. Os caminhos de arquivos
não precisam coincidir entre máquinas. O cache e o plano ficam no PC. A geração
solicita apenas planejamento (`ComputePathToPose`, com `use_start: true`), sem
enviar comandos de navegação ou manipulação ao robô.

Objetivos:

| `--objective` | Critério |
| --- | --- |
| `visits` | Menos visitas; distância desempata. |
| `distance` | Menor comprimento total dos caminhos Nav2; visitas desempatam. |
| `visits_then_distance` (padrão) | Mesmo critério de `visits`, com prioridade explícita. |

O empilhamento deve ser concluído em uma única viagem à workstation de empilhamento, em qualquer
objetivo. O gerador coleta os cubos necessários antes de concluir a pilha;
a ordem dos cubos é livre e o executor atualiza o apoio após cada depósito.
Se a capacidade de carga e da garra
não permitir essa viagem única, a geração falha sem gravar um plano parcial.

O cabeçalho de comentários mostra os objetos iniciais e finais de cada área
ativa, conforme o arquivo de equipe do Commander, incluindo áreas vazias e
objetos que permanecem no lugar. As posições `table`, `containers`, `levels`, `slots` e `stack` também aparecem
quando declaradas nesses estados.

Todos os planos começam em `start` e têm `finish: true`. O trajeto de `start`
à primeira área e da última área a `finish` participa do custo. O resumo
separa visitas de trabalho e a navegação final. A distância soma os segmentos
XY dos caminhos retornados pelo Nav2; não inclui busca lateral, recuo,
alinhamento ou movimentos do braço. Ela depende do mapa, inflação e keepout do
planner separado; obstáculos vistos pelo lidar durante a execução podem exigir
outros caminhos. O resultado não garante que a distância real durante a execução
será igual.

A busca considera garra, compartimentos, coleta antes da entrega, dependências
da pilha e o ciclo store/retrieve obrigatório para PP. O padrão é
`--cargo-slots left right`, igual ao executor. A busca é exata para esse modelo;
se atingir `--time-limit` (60 s, somente a busca) ou `--max-states` (500000),
encerra com erro e não publica um plano parcial. Os caminhos são calculados
antes de iniciar esse limite. A saída é validada pelo loader e pelo escalonador
do executor antes de ser publicada. Use `--force` para substituir uma saída.
O `plan_id` é o nome do YAML sem extensão.

As distâncias são calculadas por par **direcionado**, incluindo as orientações
das poses, e persistidas após cada cálculo bem-sucedido em
`~/.cache/mission_manager/nav2_distances.json` (respeita `XDG_CACHE_HOME`).
Use `--cache /outro/caminho.json` para escolher outro arquivo. O cache identifica
o mapa e sua imagem, frame, máscara keepout, configuração do filtro e parâmetros
do planner/costmap estáticos. Alterar esses dados ou uma pose exige novo cálculo.
O planner separado precisa estar ativo mesmo quando os pares estão no cache,
para conferir esse contexto. O buffer interno mutável do NavFn não identifica
o cache: limpar a célula inicial durante o cálculo não invalida as distâncias.
Uma alteração real no mapa, máscara ou parâmetros durante a geração causa erro.
Pares inacessíveis são excluídos da busca e não são gravados no cache; falhas de
comunicação e timeouts encerram a geração.

A validação dos extremos lê a tolerância do plugin NavFn selecionado: o destino
aceita o limite por eixo X/Y usado pelo planner, incluindo o canto diagonal de
seu quadrado de busca. O início aceita a quantização da grade (diagonal de uma
célula). Desvios acima desses limites continuam causando erro, com o par de
áreas, o desvio medido em centímetros e os limites utilizados.

Conversão do contrato de equipe v3 (edição 2026):

| Campo do Commander | Uso no plano |
| --- | --- |
| `objects: [{id: ..., color: BLUE ou RED}]` | IDs e cores explícitos; o parser confere a cor dos cubos nos contêineres. |
| `obj_ids` | Conjunto de objetos da área; a ordem não define posição nem pilha. |
| `table` | `place_on_table`, mesmo quando há contêineres na mesma WS. |
| `containers: {RED: [...], BLUE: [...]}` | `place_in_container` com `tag_ids` e `container_color` explícitos. |
| `levels: {BOTTOM: [...], TOP: [...]}` | Coleta no nível inferior e `place_on_shelf` no superior; pode ser na mesma SH. |
| `slots: {referência: objeto ou null}` | `place_on_precision_table` na referência indicada, sem relação com o ID do cubo. |
| `stack: [...]` | Uma tarefa `stack` agrupada sobre `stacking_areas.<área>.reference_tag`, sem impor a ordem dos cubos. |
| `precision_tables.<área>.slot_tags` | Todas as referências PP, na ordem física da esquerda para a direita. |

A pilha de `stack: [13, 8]`, com `reference_tag: 200`, gera
`{action: stack, tag_ids: [8, 13], support_tag_id: 200}`. A ordem da lista
`stack` do Commander não restringe o plano: o executor escolhe o primeiro cubo
e usa o topo confirmado como apoio para o seguinte.
A referência da pilha pertence à **workstation indicada em `stacking_areas`**;
as referências da **PP** identificam os slots.

Em ATT1 e FINAL, `stacking_areas: {WS_7: {reference_tag: 200}}`, por exemplo,
reserva a WS_7 para a pilha: começa vazia, mantém `table: []` e não hospeda
contêineres. A chave `stack` é obrigatória nessa WS nos dois estados. Nas demais
provas o bloco não aparece e essa mesa funciona como uma WS comum. Não há área
`ST` nem um ID fixo de workstation no importador.

O gerador usa somente o arquivo de equipe. Entregas em contêiner não usam
`possible_tag_ids`/`tag_color`, inclusive quando os dois contêineres dividem a
mesma mesa. A identidade de cada contêiner é **cor + workstation**: a mesma
cor pode existir em mesas diferentes. Objetos cujo destino semântico não mudou
permanecem no lugar, inclusive um cubo solto numa mesa com contêiner.

AMT usa exatamente `finish_state.PP.slots`, incluindo slots vazios (`null`).
Com `start_state.PP.slots: null`, descobre a ocupação durante a execução e exige
dois compartimentos disponíveis. Se o estado inicial vier explícito, gera a
organização a partir desse mapa. A opção `--pp-reference` foi removida: as
referências vêm sempre da missão.

O parser valida a união das posições contra `obj_ids`, IDs únicos, inventário
idêntico nos dois estados, contêineres presentes em ambas as fases, referências
fixas únicas e o mapa de slots completo. Rejeita o formato antigo (`cont_colors`,
`obj_ids` sem posições) antes de iniciar o planner. O YAML de saída continua no
schema de plano 2 do executor.

A ordem das listas `table`/`levels` fica registrada no cabeçalho; o depósito em
mesa/prateleira continua escolhendo espaço com a percepção, sem controlar uma
coordenada horizontal por cubo. Como nas provas do gerador, coleta em prateleira
é BOTTOM e entrega é TOP. Coleta dentro de contêiner, desmontagem de pilha e
reorganização PP numa missão mista são rejeitadas quando necessárias; não são
operações geradas pelas sete provas atuais.

A metaarena usada pela ferramenta está versionada em `config/metaarena.json`, no
schema 6 do Commander. Suas 16 áreas (WS_1..WS_10, SH_1..SH_4 e PP_1..PP_2),
tipos e alturas de WS correspondem a `config/arena.yaml`. SH e PP usam
`altura_cm: null`, pois o Commander considera sua geometria fixa; as alturas
calibradas e as poses de todas as áreas continuam em `config/arena.yaml`.
O inventário mantém 14 cubos e dois contêineres de cada cor. A WS_4 mantém a
zona de empilhamento com `empilhamento: true`, `max_pilha: 3` e
`tag_referencia: 200`.
O arquivo de equipe pode indicar outra WS para a pilha em cada prova. O arquivo antigo não tinha
referências: foram acrescentados os padrões do Commander, **PP_1/PP_2 101..107 e referência de empilhamento
200**. Ajuste esses campos aos IDs físicos antes de gerar missões; o Commander
atual valida referências >= 100. O importador de planos usa os IDs declarados
na task, inclusive uma referência 41 fornecida por outro exportador.

Para gerar tasks com a metaarena versionada, execute a partir de `~/ros2_ws`:

```bash
python3 src/atwork_commander/main.py \
  --metaarena src/cbr_work/mission_manager/config/metaarena.json \
  checar
python3 src/atwork_commander/main.py \
  --metaarena src/cbr_work/mission_manager/config/metaarena.json \
  gerar FINAL --seed 42 --saida /tmp/commander
```

O painel `tools/robot_test_dashboard` usa esses caminhos como padrão para novas
preferências. Em instalações com preferências já salvas, atualize os campos
**Pasta do Commander** e **Metaarena JSON** para esses arquivos. A configuração
pessoal antiga não é sobrescrita. O JSON também é instalado no share do pacote.

`--planner-id`, `--path-action`, `--map-server`, `--planner-server`,
`--costmap-node`, `--costmap-service`, `--keepout-server`, `--filter-info-server`
e `--timeout` permitem usar outro namespace do planner separado. Os endpoints
precisam compartilhar um namespace não vazio, e costmaps com camadas de lidar
são rejeitados. Veja as opções com `ros2 run mission_manager generate_plan --help`.

Para executar, coloque o arquivo no `plans_directory` usado pelo nó, recompile
se necessário para instalar o novo YAML, e envie seu `plan_id` à action.

```bash
ros2 launch mission_manager mission_manager.launch.py
```

```bash
ros2 action send_goal /mission/execute interfaces/action/ExecuteMission \
  "{plan_id: example_transport}" --feedback
```

O campo opcional `start_pose` é o nome de um local de `arena.yaml`: `start`,
`finish` ou uma chave de `service_areas` (por exemplo, `WS_1` ou `PP`). Vazio
ou omitido mantém a localização atual. Quando preenchido, publica uma estimativa
em `/initialpose`, como o **2D Pose Estimate** do RViz, com a pose e o frame da
arena. Isso informa onde o robô já está; não move o robô até o local.
Depois da publicação, aguarda `start_pose_wait_s` segundos (padrão: `3.0`)
para estabilizar a localização antes de iniciar a missão e a navegação.
A espera é fixa, permite cancelar a missão e não depende de confirmação de
`/amcl_pose`. Configure esse parâmetro em `config/mission_manager.yaml` ou com
`ros2 param set /mission_manager start_pose_wait_s 3.0` para as próximas missões.
O valor deve ser finito e não negativo; `0.0` desativa a espera. Sem `start_pose`,
essa espera não é aplicada.
Antes de executar cada missão, depois dessa espera quando aplicável, tenta limpar
os costmaps local e global pelos serviços `clear_local_costmap_service` e
`clear_global_costmap_service`. Aguarda cada serviço e sua resposta usando
`server_timeout_s`. Falhas geram apenas um aviso no log; a limpeza do outro
costmap e o fluxo da missão continuam normalmente.
Local desconhecido retorna `CONFIGURATION_ERROR` sem publicar.
O tópico de envio é configurável por `initial_pose_topic`.
O local informado também passa a ser a localização lógica inicial da missão.

```bash
ros2 action send_goal /mission/execute interfaces/action/ExecuteMission \
  "{plan_id: 7_final_test, start_pose: start}" --feedback
```

No Banana, com a stack ROS já iniciada, crie as opções do teclado com:

```bash
~/ros2_ws/.venv/bin/python \
  ~/ros2_ws/src/cbr_work/tools/banana_missions/install_menu.py
```

Isso cria uma pasta `~/Missao_<plan_id>` por plano do código-fonte. Selecione
com Cima/Baixo e aperte Enter. Todas enviam `start_pose: start`, carregam o
ambiente ROS e o perfil DDS `banana`; o menu aguarda o resultado da action.
O robô deve estar fisicamente em `start` antes de confirmar. Logs do menu
ficam em `~/logs/`. Durante uma missão iniciada pelo menu, pressione **Voltar**
para solicitar o cancelamento da action. O cliente cancela somente o goal dessa
execução e aguarda o resultado final antes de devolver o controle ao menu.
Se Voltar for pressionado antes do envio, a missão não é enviada; se a aceitação
estiver pendente, o cancelamento é solicitado assim que o goal for aceito.
Enquanto isso, os outros botões ficam sem ação e o menu não redesenha o OLED.
Esse botão não cancela missões iniciadas por outros clientes/terminais.
Com `show_menu_when_idle: true` em `base_hardware/config/face.yaml`, a carinha
reserva o OLED somente enquanto `/mission/active` é verdadeiro. Entre missões,
o menu volta a exibir as opções e ler os botões. O menu e a carinha usam
`/tmp/cbr_mission_face.lock` para essa reserva; o arquivo pode continuar no
disco, mas o bloqueio é liberado automaticamente se o processo morrer.
Após mudar a action, recompile `interfaces` nos três computadores e reinicie
os processos ROS que usam esse contrato.

Para executar o exemplo com contêineres e depósitos nas workspaces, migrado
pelos passos ativos do arquivo original:

```bash
ros2 action send_goal /mission/execute interfaces/action/ExecuteMission \
  "{plan_id: transportar_container_empilhar}" --feedback
```

Somente uma missão é executada por vez. Falhas sem recuperação encerram a missão;
uma coleta não encontrada na posição atual retorna à seleção de tarefas. O
cancelamento é propagado para o goal filho ativo. O fallback de mesa existente
é preservado para depósitos em mesa/contêiner, com destino efetivo registrado.

## Estado do mundo

O `mission_manager` é o dono do estado lógico da garra e dos compartimentos.
Depois de validar o plano e a arena, cada nova missão reinicia esse estado como
conhecido, com garra e slots vazios. Antes de cada action física, o gerenciador
valida a precondição, preenche explicitamente o ID do objeto e somente depois
do resultado confirmado faz o commit da transição. Timeout, perda de comunicação,
cancelamento sem resultado ou efeito físico ambíguo tornam o estado desconhecido
e bloqueiam novas operações automáticas na execução atual. Uma nova missão
válida reinicializa esse estado e começa do zero.

Para soltar o objeto que está na garra em um contêiner detectado na área atual,
use um passo como este em um plano YAML:

```yaml
- action: place_in_container
  tag_ids: [1]
  container_color: blue
```

`container_color` aceita `red` ou `blue`. O gerenciador envia a altura da área
de serviço e confirma a saída do objeto da garra somente quando a action relata
o depósito físico.

O snapshot atual é publicado em `/mission/state` com QoS `transient_local`.
Seu `active_operation` mantém a última ação visual recebida até outra ação
relevante chegar. Navegação e análise são selecionadas ao despachar a action.
`place_on_shelf`, `retrieve` e `store`, que não fazem percepção interna,
selecionam o rosto assim que o executor escolhe a operação. Também trocam
o rosto no despacho quando chamadas diretamente. Toda fase `OBSERVING`
seleciona `analyze_scene`, inclusive dentro de outra ação.
Coleta e depósitos que analisam o destino aguardam o feedback:
`APPROACHING`, `GRASPING`, `RETREATING` ou `RELEASING` selecionam a operação
correspondente. Por exemplo, `place_in_container` mantém `analyze_scene`
durante a busca e muda para o depósito ao encontrar o contêiner e iniciar
o movimento até ele, antes de abrir a garra. Uma nova busca volta a mostrar
análise. Na coleta da SH, `pick` aparece após confirmar o cubo, antes da
passagem por `home` e da preparação da pose baixa. Em `stack` e
`place_on_precision_table`, a referência encontrada seleciona o rosto da
operação antes do cálculo da pose do braço, após concluir o alinhamento.
Tentativas que apenas localizam o alvo para alinhar a base mantêm o rosto
de análise; a operação só aparece quando a tentativa vai executar o braço.
O gerenciador verifica `require_alignment` em stack/PP e `alignment_completed`
na coleta SH: feedback de aproximação recebido numa chamada apenas de
alinhamento continua selecionando análise, sem antecipar o rosto de execução.
Agendar uma coleta ou depósito com percepção não antecipa seu rosto.
`VALIDATING`, `PREPARING`, `RECOVERING` e ajustes laterais mantêm o rosto atual.
Por exemplo: navegação → análise → ajuste lateral (mantém análise) → nova
análise (mantém análise) → coleta. Expressões repetidas não reiniciam a animação;
uma expressão diferente substitui a anterior imediatamente.
O estado de inventário continua sendo reconciliado somente pelos resultados
físicos; o feedback visual não altera o plano nem confirma efeitos de ações.

A última ação visual recebida prevalece também em execução paralela, sem
prioridades nem restauração de operações anteriores ao concluir ou cancelar
uma action. O estado visual é limpo no início e no encerramento da missão.
Feedback tardio de uma action concluída é ignorado pela tela, preservando
os callbacks usados pela execução.

O destino da navegação também é publicado em `/mission/navigation_target`
(`std_msgs/msg/String`, reliable/transient_local, profundidade 1), configurável
por `navigation_target_topic`. O valor é o identificador real do passo, como
`WS_5`, `SH_1` ou `PP`. Ele é publicado antes de navegar e limpo ao concluir,
falhar ou cancelar. A tela da base usa esse tópico para alternar o rosto original com uma placa
grande `WS_5` por 2 s a cada 6 s
sem alterar o contrato de `ManipulationState`. Falhas nesse feedback visual
não interrompem a navegação.
Não existe uma API de estado usada pelo servidor de manipulação: `WorldState`
permanece interno ao gerenciador e é o ponto de extensão para incorporar
futuramente estados de objetos, estações e outros elementos da arena.

## Validação

Depois de compilar e carregar o workspace:

```bash
colcon build --packages-select interfaces manipulation mission_manager
source install/setup.bash
colcon test --packages-select mission_manager
colcon test-result --test-result-base build/mission_manager
```

O teste abaixo inicia o executor completo e servidores ROS simulados para
Nav2, FollowWall, visão e manipulação. Usa um domínio local separado; escolha um
`ROS_DOMAIN_ID` que não esteja em uso. Confirma 12 passos do exemplo
`test/fixtures/ros_visit_smoke.yaml`, transferências internas e a tag 3
armazenada ao sair da ws1. A fixture é separada dos planos usados no robô:

```bash
ROS_DOMAIN_ID=177 ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=/tmp/mission_visits_ros_logs \
  /usr/bin/python3 src/cbr_work/mission_manager/test/ros_visit_smoke.py
```

A execução simulada não substitui a calibração e o teste físico das trajetórias.

### Entrega na mesa de precisão (PP)

Declare a mesa com `type: PP` em `config/arena.yaml`. A tarefa distingue a tag
do objeto transportado (`tag_id`) da tag fixa da mesa (`reference_tag_id`):

```yaml
schema_version: 2
plan_id: precision_delivery
visits:
  - target: WS_1
    tasks:
      - {action: pick, tag_ids: [5]}
  - target: PP
    tasks:
      - {action: place_on_precision_table, tag_ids: [5], reference_tag_id: 42}
finish: true
```

`PP` deve existir na arena como área PP. A tag 42 é uma referência da mesa e
não entra no inventário de carga. As observações de AprilTags encontradas na
mesa são armazenadas pela mesma lógica usada nas coletas e no stack. Para a
entrega, o gerenciador calcula o destino a partir da pose memorizada e dos
alvos X/Y específicos do PP, indo diretamente à posição preferida em um único
reposicionamento. Ao confirmar a chegada, detecta a referência novamente para
calcular a pose de soltura. Se a chegada ficar incompleta, solicita alinhamento
pela nova detecção; se a tag não aparecer, mantém a recuperação e a busca.
Sem uma referência memorizada, detecta primeiro e depois alinha a base.

Os alvos de alinhamento são `pickup_recovery.precision_preferred_tag_x_m` e
`precision_preferred_tag_y_m`, independentes do stack. Calibre esses alvos junto
com `placements.precision_table.reference_offset_xyz` no pacote `manipulation`,
para que a cavidade fique ao alcance do braço. O offset é somado em metros no
referencial `arm_base_link`. Antes de executar, configure o offset real e
marque `calibrated_reference: true` no perfil PP.

### Organizar os alojamentos PP (Advanced Manipulation Test)

Declare apenas o destino desejado. O estado inicial e as cavidades vazias são
observados durante a execução; a mesa possui sete cavidades, inclusive quando
as sete estão ocupadas:

```yaml
schema_version: 2
plan_id: cubos_1_2_3
finish: false
visits:
- target: PP
  tasks:
  - final_state: {101: 1, 102: 2, 103: 3, 105: 4, 106: 5, 104: 6}
```

Cada chave identifica a AprilTag fixa de uma cavidade; o valor identifica a
AprilTag do objeto destinado a ela. Referências e objetos devem usar IDs diferentes.
`null` exige a cavidade vazia. Cavidades omitidas não têm ocupação final prescrita
e podem receber objetos excedentes. Objetos já confirmados no destino ficam no
lugar. IDs de objetos devem ser únicos dentro de `final_state`.

Em PP, as referências são identificadas pelos IDs declarados na missão:
chaves de `final_state`/estado inicial e `reference_tag_id` das tarefas.
O gerenciador reúne essas referências por área, considerando todas as visitas,
e separa as detecções por ID. Tags com outros IDs são objetos,
independentemente da altura Z. Não é necessário configurar IDs na arena.
O pick busca o `tag_id` do objeto; o place busca o `reference_tag_id` da referência.

```yaml
# config/arena.yaml — geometria da cavidade
precision_perception:
  slot_offset_x_m: 0.0
  slot_offset_y_m: 0.0675
  occupancy_radius_m: 0.025
```

Os offsets XY indicam o centro da cavidade em relação à referência e devem
coincidir com XY de `placements.precision_table.reference_offset_xyz` em
`manipulation/config/profiles.yaml`. O raio XY determina quando um objeto
observado ocupa a cavidade; calibre-o para distinguir cavidades vizinhas.
A referência precisa aparecer em uma análise válida na posição atual para
considerar o slot vazio. Ausência da referência, frames sem TF e detecção
ambígua interrompem a operação em vez de presumir uma cavidade livre.

O fluxo prioriza objetos observados fora do destino e objetos já armazenados.
Sem carga pendente e sem candidato na posição atual, a organização percorre
os pontos de busca procurando qualquer cubo que precise mudar, em vez de fixar
o primeiro ID pendente do YAML. A cada imagem, prefere candidatos visíveis na
posição atual antes de retornar a objetos memorizados em outros pontos. Pontos
já analisados na mesma distância e iluminação são dispensados nessa varredura;
assim, a análise inicial em 0 não é repetida antes de ir a 325 ou -325. Coletas
e depósitos preservam o histórico da varredura: a origem conhecida é marcada
como liberada após coleta confirmada, a posição antiga do objeto é removida e
o destino recebe o objeto após depósito confirmado. Esses efeitos atualizam
a ocupação esperada, sem transformar uma imagem antiga em pose válida de pick.
Depois do depósito, uma nova análise verifica a inclinação e o alinhamento do cubo recém-colocado
e executa o ciclo de correção descrito abaixo. A seleção pode então seguir ao
próximo ponto ainda não analisado. Só após esgotar os
pontos restantes revisita as posições antigas uma vez, se ainda houver pares
não confirmados. A ocupação para decidir o depósito continua exigindo imagem
atual.
Cada nova análise, inclusive durante a busca de um objeto, reconhece os pares
referência/objeto já corretos e os marca como concluídos. Antes do pick, essa
decisão é reavaliada com a imagem disponível: se o objeto procurado já estiver
em seu destino, a coleta é dispensada e a organização segue para os pendentes.
Isso não exige uma foto adicional nem conhecer a referência antes de buscar o
cubo. Um slot ainda não observado não é considerado vazio nem incorreto.
Após recuperar o alcance reposicionando a base, a organização faz a análise
antes de repetir o pick. Se a referência agora visível confirmar o cubo correto,
dispensa a coleta. Caso contrário, fornece a pose dessa análise ao pick para
evitar uma segunda análise dentro da action.
A referência de destino não precisa ser conhecida antes da coleta: ela é
procurada depois de coletar e armazenar o cubo. Referências já memorizadas permitem
ir diretamente à posição preferida, com uma única análise da ocupação no destino.
Se ocupada, a pose dessa mesma análise é usada para coletar o ocupante, sem nova
análise ou alinhamento de coleta. Depois: armazenar o ocupante → recuperar o cubo
correto → analisar e depositar na própria action de place. O ocupante deslocado
é o próximo a organizar. Não há análise intermediária para confirmar que a
cavidade esvaziou. Após o depósito há uma nova análise para verificar a tag colocada.
O resultado físico de coleta/soltura atualiza o estado esperado dos slots.

A posição de alinhamento é reaproveitada no place. Só é necessário retornar à
referência se a base tiver mudado ao acessar a carga; falhas de alcance mantêm
os mecanismos de recuperação. A análise final no próprio place localiza a
referência e recusa liberar sobre outro objeto antes de abrir a garra.

Se essa análise final detectar ocupação que não apareceu antes, a organização
continua: o cubo na garra volta ao compartimento liberado pelo retrieve, a
ocupação atualiza o planejamento, o ocupante é retirado e armazenado e o depósito
é tentado novamente. Com os dois compartimentos cheios, primeiro se deposita um
cubo em seu destino vazio; se ambos os destinos estiverem ocupados, uma cavidade
vazia pode servir de apoio temporário, respeitando o ciclo store/retrieve. Esse
apoio não conta como conclusão do slot: o cubo será levado ao destino final.
Os slots que a análise contradizer deixam de ser considerados concluídos.

Falhas transitórias de percepção, movimento, servidor ocupado ou indisponível
no place PP permitem até duas novas tentativas, somente se o resultado confirmar
o cubo ainda na garra. Pedidos repetidos de alinhamento também têm recuperação
limitada. Recuperações de ocupação podem replanejar dentro de até 84 iterações
da organização; falhas persistentes e estado físico desconhecido continuam
interrompendo a missão, preservando o inventário.

Todo cubo passa por armazenamento e retirada antes do primeiro depósito PP.
Os redepósitos do ciclo de correção recolhem e devolvem diretamente ao mesmo slot.
A visita requer garra vazia e pelo menos dois compartimentos internos livres;
isso resolve ciclos mesmo com a mesa cheia. Um objeto sem destino pode ficar
armazenado enquanto a cadeia avança para uma cavidade livre. Ao terminar, objetos
excedentes usam cavidades omitidas disponíveis ou permanecem na carga interna,
respeitando a capacidade. A carga restante é considerada nas próximas visitas da mesma missão. Uma nova
missão não apaga o inventário PP remanescente: exige recuperação dessa carga.
Não se usa uma zona livre da mesa ou um contêiner como apoio. Os movimentos de
rebolada configurados em `placements.precision_table.base_wiggle` continuam
antes da abertura da garra.

A busca de referências e objetos usa `pickup_recovery.search_positions_mm`
e, depois, `safety_search_positions_mm` na distância de segurança. Se uma
referência memorizada não aparecer depois do alinhamento, o gerenciador busca
nessas posições antes de falhar. O mesmo vale para um ocupante que sumiu da
análise e para tags ausentes nas actions de pick/place em PP. Para uma referência
ainda não localizada, a organização reaproveita as análises válidas da visita:
primeiro busca em posições onde sua presença ainda não foi verificada. Pegar e
armazenar um cubo invalida a ocupação, mas mantém o histórico de referências
fixas. Exemplo: após analisar 0 e 325 sem ver a referência, busca primeiro em
-325, sem repetir a análise em 325 nem voltar antes a 0. O histórico distingue
área, distância frontal, posição lateral, iluminação e IDs de referências
(independentes dos IDs de objetos). Se todas as posições restantes falharem,
revisita as negativas antigas uma vez: uma coleta pode revelar uma tag antes
encoberta. Referências já conhecidas que sumirem após alinhamento mantêm busca
própria, e a ocupação do destino continua exigindo observação atual.
Só a busca esgotada causa falha por
tag ausente; cancelamento, falhas de percepção e incerteza física continuam
interrompendo a execução. A carga física permanece registrada. O número de operações é decidido durante a
execução; o total no feedback começa como estimativa e cresce se necessário.

O formato antigo com `start_state` e `final_state` continua aceito e usa o
planejador da distribuição declarada. Esses dois mapas precisam ter os mesmos
slots e objetos. A organização exige `type: PP`, offset calibrado e não pode ser
misturada com actions explícitas dentro da mesma visita.


Erros de `ExecuteMission` aparecem no próprio resultado de
`ros2 action send_goal /mission/execute interfaces/action/ExecuteMission "{plan_id: 7_final_test}" --feedback`.
O servidor aceita a solicitação no protocolo ROS 2 e valida o plano antes de
iniciar a missão. Se houver erro, encerra a action com status `ABORTED`,
`completed_steps: 0`, código `CONFIGURATION_ERROR` e o motivo em `message`.
Solicitações durante outra missão retornam `BUSY`, sem alterar a missão atual.
Ao encerrar uma missão validada, `message` também informa o tempo total de
execução em segundos, por exemplo: `Tempo total de execução: 123.45 s.`.
A medição inclui a validação, a execução e a limpeza final, usando um relógio
monotônico; também aparece se a execução falhar ou for cancelada.
A validação informa tags coletadas sem entrega e suas visitas/tarefas; para
outros bloqueios, informa uma configuração alcançável, tarefas pendentes,
localização dos objetos, garra e ocupação dos slots. O mesmo erro é registrado
em nível ERROR no log do nó e em `/rosout`.

O identificador deve ser o nome do YAML sem extensão, iniciando por letra ou
número e contendo apenas letras ASCII, números, hífen e sublinhado.
Após atualizar a interface `ExecuteMission`, recompile `interfaces` e
`mission_manager` também nos computadores que enviam essa action e reinicie os nós.

### Verificação e correção de inclinação e alinhamento na PP

Após cada `place_on_precision_table` confirmado, tanto em entregas explícitas
quanto na organização por `final_state`, o gerenciador analisa novamente
AprilTags com a garra vazia. Uma imagem válida sem a tag do cubo recém-depositado
é aceita como colocação correta. Ausência de frames válidos ou erro de análise
é uma falha de verificação e gera pendência; não equivale a uma tag ausente.
Depósitos no fallback da mesa comum não acionam a correção PP.

A inclinação usa a mesma geometria de `CorrectPrecisionPlacement`: normal da
face superior em `arm_base_link`, aceitando os dois sentidos do eixo Z da tag.
Yaw sozinho não provoca correção. Acima do limiar, quando o lado mais próximo
do robô está elevado, recolhe o cubo e deposita novamente no mesmo slot, seguindo
o tratamento de cubo fora do raio. A identificação dessa direção usa a normal
completa, incluindo yaw, e a direção horizontal do cubo para a origem do braço.

Nas demais direções de inclinação, o gerenciador chama
`/manipulation/correct_precision_placement` com a detecção dessa análise e faz
uma nova análise após o empurrão. O empurrão não altera o inventário.

A inclinação tem prioridade sobre o alinhamento XY. Quando o cubo está nivelado,
a mesma análise precisa conter a tag do cubo e sua referência. A verificação usa
um ponto deslocado da referência no plano XY de `arm_base_link`, como a checagem
de ocupação, mas com parâmetros próprios em `config/arena.yaml`:

```yaml
precision_perception:
  placement_offset_x_m: 0.0
  placement_offset_y_m: 0.0525
  placement_radius_m: 0.02
```

O ponto é `(ref.x + placement_offset_x_m, ref.y + placement_offset_y_m)`.
O offset Y define o comprimento e sentido da linha a partir da referência
(+Y segue a mesma convenção de `slot_offset_y_m`); o offset X ajusta o paralelo.
O centro da tag do cubo deve ficar dentro do círculo XY de `placement_radius_m`
nesse ponto. Não compara yaw das tags nem usa Z nessa checagem, mantendo a
geometria da ocupação. Esses valores são independentes de `slot_offset_*` e
`occupancy_radius_m`; calibre-os para o depósito correto. O raio deve ser positivo.
Se a tag do cubo aparecer, mas a referência de apoio não, considera o depósito
incorreto e segue o mesmo recolhimento/redepósito de um cubo fora do raio. A
inclinação mantém prioridade: se o lado próximo do robô estiver elevado, recolhe
e deposita novamente; nas demais direções, empurra e analisa novamente antes de
aplicar essa regra. Tag do cubo ausente em análise válida continua
seguindo a regra de aceitação descrita acima.

Se a tag reaparecer ainda inclinada após o empurrão, ou estiver nivelada fora do
raio configurado, recolhe o mesmo cubo e deposita novamente no mesmo
`reference_tag_id`. Cubo nivelado e desalinhado não recebe empurrão. A posição da próxima correção
sempre vem de uma análise posterior ao novo depósito. Os parâmetros ROS em
`config/mission_manager.yaml` são:

```yaml
precision_placement.max_cycles: 2
```

O depósito original conta como o primeiro ciclo. Cada ciclo pode empurrar uma
vez; com dois ciclos há no máximo um recolhimento/redepósito imediato. O limiar
é configurado apenas em `precision_correction.tilt_threshold_deg` no
`manipulation/config/manipulation.yaml` (padrão: 3 graus). A missão consulta esse
parâmetro pelo serviço ROS `manipulation_server/get_parameters` a cada verificação
de uma tag visível, incluindo alterações feitas em execução. O goal da action
não recebe limiar. Falha ao consultar o parâmetro gera uma pendência de
verificação; o gerenciador não usa um valor local substituto.

Esgotados os ciclos com inclinação ou desalinhamento persistente, registra uma pendência por área
e tag, guardando o slot e o ponto da base para revisita. A rota segue para os
demais cubos e visitas, sem desfazer a entrega no escalonador. Após a rota normal,
as rodadas adicionais de `mission_recovery_rounds` revisitam somente essas
pendências, junto das demais recuperações já existentes. Isso também funciona
em planos sem `finish`. Cada cubo recebe sua sessão antes do próximo cubo; uma
nova rodada só começa após tratar todas as pendências da rodada atual.

Na revisita, faz uma nova análise. Tag ausente ou cubo nivelado e alinhado resolve
a pendência. Se ainda estiver inclinado ou desalinhado, inicia uma sessão de até
`max_cycles` novos recolhimentos/depósitos, verificando inclinação antes do
alinhamento e empurrando apenas quando necessário. Ao resolver, remove apenas
a falha correspondente àquela área/tag. Ao esgotar as rodadas, as tags ainda
pendentes permanecem no relatório de falhas; segue a regra existente que impede
`finish` enquanto houver falhas. Cancelamento e resultado de action incerto
continuam interrompendo o fluxo; uma falha que deixe um cubo na garra deve ser
tratada pelos mecanismos existentes de recuperação de carga antes de seguir.

### Prazos e recuperação de contêineres

Erros inesperados consomem o mesmo `operation_max_attempts` dos erros de domínio.
As esperas por actions continuam contando tempo durante a recuperação do braço.
O YAML define `navigation_timeout_s: 120.0`, `manipulation_timeout_s: 300.0` e
`mission_recovery_rounds: 1` (uma revisita adicional). Estados incertos suspendem
movimentos; falhas confirmadas seguem os tratamentos de preservação de carga,
descarte de tarefa ou fallback descritos acima.

Contêiner ausente ou fora da faixa Y configurada em manipulação leva à próxima
posição de busca. Uma cena negativa já conhecida não é analisada repetidamente.
Se o depósito em alvo válido falhar, o executor centraliza a base pelo contêiner
observado, faz uma nova análise e tenta novamente. Esse alinhamento usa a mesma
memória das entregas seguintes. O limite é `operation_max_attempts` por ponto;
após esgotá-lo, a busca continua pelos pontos restantes. O fallback da mesa só
ocorre após esgotar as posições normais e de segurança, incluindo as análises
com LED ligado/desligado. Se a soltura já foi confirmada, não repete o depósito.

O cliente do menu possui limites por variáveis de ambiente:
`CBR_MISSION_MAX_ATTEMPTS=2`, `CBR_MISSION_WAIT_TIMEOUT_S=10` por janela de espera
do servidor/aceitação/cancelamento, e `CBR_MISSION_RESULT_TIMEOUT_S=3600` para o
resultado. Ao exceder o prazo do resultado, solicita cancelamento; sem confirmação
de encerramento, informa a incerteza e não reenvia. Consulte `/mission/get_status`
antes de iniciar outra execução.

O cliente externo de `bringup/scripts/mission_client.py` aceita as mesmas
variáveis, além de `--max-attempts`, `--wait-timeout-s` e `--result-timeout-s`.
Ele preserva o cancelamento explícito: ao exceder o prazo, desconecta e informa
a incerteza, sem cancelar nem reenviar a missão.
