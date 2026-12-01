# manipulation

Servidor ROS 2 que transforma MoveIt e percepção em ações semânticas. Os
objetos são sempre coletados sobre uma mesa. Cada tipo de depósito possui uma
interface própria; a antiga action genérica `PlaceObject` foi removida.

## Actions

```text
manipulation/pick
manipulation/store
manipulation/retrieve
manipulation/place_on_table
manipulation/place_in_container
manipulation/stack
manipulation/correct_precision_placement
manipulation/place_on_shelf
manipulation/place_at_pose
manipulation/prepare
```

Situação atual dos depósitos:

- `place_at_pose`: funcional, para calibração, testes e poses explícitas;
- `stack`: lógica implementada e habilitada com o offset configurado no perfil;
- `place_on_shelf`: habilitado com a pose alta fixa `place_on_shelf_high`;
  as juntas no SRDF são fictícias e precisam ser calibradas antes do uso no robô;
- `place_on_table`: depósito disponível após preencher yaw, offset e região;
  análise de obstáculos por AprilTags disponível após calibrar a região de busca;
- `place_in_container`: habilitado para soltar no centro do contêiner detectado
  da cor solicitada;
- `correct_precision_placement`: correção independente de um cubo inclinado
  na mesa de precisão, sem integração com missão.

Todas as actions que movem um objeto recebem seu ID explicitamente.
`manipulation` não consulta, valida nem altera o estado da missão: executa o
comando físico recebido e informa no resultado se o efeito sobre a carga ficou
conhecido. O `mission_manager` é responsável por autorizar a operação antes do
envio e atualizar seu inventário depois do resultado.
No empilhamento, `support_tag_id` identifica apenas o cubo de apoio.
As coordenadas X, Y e Z do apoio são obtidas da pose 3D dessa AprilTag; a
altura da WS é enviada para permitir a detecção opcional de containers parciais
na mesma sessão visual.

## Correção do cubo na mesa de precisão

`CorrectPrecisionPlacement` é exposta como action em
`/manipulation/correct_precision_placement`. O `mission_manager` também a utiliza
após verificar a inclinação de um cubo recém-depositado na PP. O servidor de
manipulação continua sem executar missões ou ciclos de redepósito por conta
própria. Exemplo independente para o cubo 7:

```bash
ros2 action send_goal /manipulation/correct_precision_placement \
  interfaces/action/CorrectPrecisionPlacement '{tag_id: 7}' --feedback
```

Sozinha, a action vai ao estado de observação `tabletop` (ou ao
`observation_state` solicitado) e analisa AprilTags. Para reutilizar a análise
imediatamente anterior, envie `use_observed_detection: true` e a mensagem
`observed_detection`, como na `pick`. Essa análise deve ter ocorrido **depois do
depósito**, no mesmo ponto da base. O resultado informa `used_observed_detection`;
a detecção fornecida não é apresentada como uma nova captura em `scene_observation`.

A tag deve estar centralizada na face superior. A normal pode apontar para cima
ou para baixo, conforme a convenção dos eixos da tag; o cálculo escolhe o sentido
voltado para cima no referencial `arm_base_link`. A mesa é
considerada horizontal nesse referencial. A inclinação medida é o ângulo total
entre a normal da tag e +Z; yaw sozinho não provoca correção. A projeção dessa
normal no plano XY define o empurrão, partindo do lado elevado para o lado baixo,
inclusive com roll, pitch e yaw combinados.

O parâmetro ROS `precision_correction.tilt_threshold_deg` em
`config/manipulation.yaml` define o limiar (padrão **3 graus**). Só há movimento
se a inclinação for maior que o limiar. No caso nivelado, não fecha a garra nem
envia poses de correção. Exemplo de ajuste em execução:

```bash
ros2 param set /manipulation_server precision_correction.tilt_threshold_deg 4.0
```

Durante a missão, o gerenciador consulta esse mesmo parâmetro pelo serviço ROS
`manipulation_server/get_parameters` a cada verificação de uma tag visível.
O limiar fica configurado apenas no servidor de manipulação; não faz parte do
goal da action.

Quando necessário, fecha totalmente a garra (`closed`) e executa aproximação
lateral, empurrão e recuo à mesma pose de aproximação, mantendo sua altura e
orientação. Só depois retorna ao estado nomeado `detect_apriltags`, sem uma
pose intermediária de subida. São
objetivos separados do MoveIt, com as restrições de pegada; não usa trajetória
cartesiana. O planejador determina o caminho entre alvos: estes não garantem
um segmento reto durante o contato. Não há espera adicional, repetição do
empurrão ou análise final automática.

Os parâmetros `precision_correction.*` são lidos a cada goal:

| Parâmetro | Padrão | Uso |
| --- | --- | --- |
| `tilt_threshold_deg` | 3.0 | Inclinação máxima aceita sem empurrar |
| `cube_size_m` | 0.042 | Aresta do cubo |
| `approach_clearance_m` | 0.015 | Folga antes do contato nominal |
| `push_distance_m` | 0.006 | Curso após o contato nominal |
| `pusher_radius_m` | 0.005 | Distância horizontal entre TCP e contato na garra fechada |
| `tcp_z_offset_m` | 0.0 | Ajuste do TCP relativo à altura do centro do cubo |
| `velocity_scale` | 0.1 | Escala de velocidade da aproximação, empurrão e recuo |
| `acceleration_scale` | 0.1 | Escala de aceleração da aproximação, empurrão e recuo |

O centro do cubo é calculado a partir da posição da tag, descontando meia aresta
na direção da normal. O contato lateral usa a interseção horizontal com o cubo
orientado. O raio do empurrador aproxima a superfície da garra fechada; calibre
esse raio e o offset vertical no robô, assim como o curso. Esses valores iniciais
não representam uma calibração física validada.

`tilt_deg` e `push_direction` retornam a geometria observada. `push_executed`
fica verdadeiro quando o alvo do empurrão termina, inclusive se o recuo ou o retorno a
`detect_apriltags` falhar depois. Sucesso significa “já nivelado” ou “sequência executada”;
não confirma o encaixe. Falha ou cancelamento interrompem a sequência e mantêm
o braço onde parou, conforme o comportamento das demais actions.

As análises retornam um `SceneObservation` comum com todas as AprilTags e
containers observados. A seleção é configurada por operação em
`vision_detectors.*`: por padrão `pick` e `stack` analisam AprilTags e
contêineres HSV juntos, `place_in_container` analisa o contêiner HSV e
`place_on_table` solicita a superfície da mesa e, por padrão, as AprilTags
na mesma sessão. A máscara da superfície aceita branco e preto; a seleção
combina a grade livre com um disco de exclusão ao redor de cada tag. A flag
`table_apriltag_blocking_enabled` (padrão: `true`) desativa tanto a análise
de AprilTags nessa operação quanto esse bloqueio quando vale `false`.
O raio do disco é `table_apriltag_clearance_radius_m` (padrão: 0,02 m).

O `PickObject` pode receber `use_observed_detection: true` e uma
`observed_detection` obtida na análise explícita imediatamente anterior à
coleta, sem nenhuma operação ou deslocamento intermediário.
Nesse modo, não posiciona a câmera nem chama análise de cena; valida ID,
referencial `arm_base_link`, valores finitos e quaternion antes de agir, e
aplica o mesmo filtro de alcance e planejamento do perfil. O resultado indica
`used_observed_detection: true`; isso não representa uma nova captura. O
cliente deve usar esse modo apenas na ação imediatamente após a análise.
Manipulação, navegação ou reposicionamento consomem essa autorização; voltar ao
mesmo ponto não a renova. Uma posição memorizada exige `false` e uma nova análise
após o alinhamento configurado. Chamadas isoladas
mantêm `false` por padrão. Tentativas internas no mesmo ponto reutilizam a
primeira captura, sem repetir fotografias a cada tentativa de planejamento.

As actions que podem analisar AprilTags recebem `apriltag_max_depth_m` e
repassam o limite à sessão do Vision. O Mission Manager preenche esse valor com
a distância frontal atual da mesa mais a margem configurada. Zero mantém a
compatibilidade de chamadas isoladas e seleciona o limite padrão do Vision.

Após confirmar o cubo, o feedback passa para `APPROACHING` antes de calcular
a pose de coleta e preparar o braço. Na SH, isso precede a passagem por
`home` e a pose baixa. A tentativa que apenas solicita alinhamento da base
mantém `OBSERVING`; o rosto de coleta só aparece na tentativa final, após
alinhar e confirmar o cubo novamente.

Quando `pickup.tabletop.reachability_filter_enabled` está habilitado, a coleta
usa seus próprios limites `reach_x/y_*`, CP e CL, definidos em
`pickup.tabletop`. Uma AprilTag detectada fora dessa região é rejeitada antes
do planejamento cartesiano e não consome uma segunda tentativa. Desabilitar a
flag preserva o envio direto da pose ao MoveIt.
Nos bloqueios do filtro e nas falhas MoveIt de código `99999`, o resultado de
`PickObject` informa `recovery_reason` e `detected_pose` para que o gerenciador
de missão possa reposicionar a base antes de repetir a detecção.
O mesmo resultado sempre inclui `observed_detections`, com a melhor observação
de cada ID encontrado nas tentativas executadas sem movimentar a base. Isso
também vale para coleta bem-sucedida e para alvo não encontrado.

A coleta superior mantém o caminho `detect_apriltags` → `approach` → `grasp`. Depois de
fechar a garra, o MoveIt planeja explicitamente o retorno primeiro para
`approach` e depois para `detect_apriltags`. Não há ponto elevado adicional nem
reprodução de trajetórias armazenadas.

O perfil `pickup.shelf_front` usa pegada frontal.
O mission manager seleciona `PrepareManipulator.profile: shelf_front` para
todas as preparações de observação em áreas SH (chegada, seleção, busca e
recuperação). O modo `OBSERVATION` usa o `observation_state` desse perfil;
perfil vazio mantém `tabletop` como padrão para outros clientes. O retorno
após depósito na prateleira também usa `pickup.shelf_front.observation_state`.
Depois de alterar a interface `PrepareManipulator`, recompile `interfaces` e
reinicie os nós de manipulação e missão com o workspace atualizado.
O filtro `reachability_filter_enabled` desse perfil fica desabilitado: depois
da tentativa de alinhamento, a pose segue diretamente ao MoveIt, sem limites
de raio ou XY da coleta. A primeira chamada retorna
`RECOVERY_ALIGNMENT_REQUIRED` com a pose detectada, antes de mover ao cubo.
Após tentar centralizar a base, o gerenciador envia `alignment_completed`.
A ação detecta novamente e aceita essa posição, mesmo fora das tolerâncias
de centralização. Então executa `home` → `pre_grasp_state`, vai diretamente à posição
do cubo e fecha a garra. Depois retorna na ordem inversa da preparação:
`pre_grasp_state` → `home`, encerrando o pick em `home`, sem pose adicional
de retreat nem retorno a `detect_apriltags`.

Dois parâmetros em `pickup.shelf_front` controlam os deslocamentos retos da base,
em metros; ambos aceitam valores não negativos e `0.0` desabilita cada etapa:

- `pre_grasp_base_retreat_m`: após a análise final e a confirmação do alinhamento,
  recua essa distância, executa `home` → `pre_grasp_state`, avança a mesma
  distância e só então executa a pegada usando o alvo da análise final.
- `post_grasp_base_retreat_m`: após fechar a garra e retornar a
  `pre_grasp_state`, recua essa distância antes de retornar a `home`.

Esses movimentos publicam somente velocidade linear X em `/cmd_vel`, reutilizando
o tópico e o referencial configurados em `base_motion.cmd_vel_topic` e
`base_motion.command_frame`; não usam FollowWall. A distância é medida pela TF
`odom` → referencial de comando. A velocidade máxima dos avanços/recuos é
`pickup.shelf_front.base_linear_max_speed_m_s` (m/s, positivo; padrão 0.05),
independente de `placements.precision_table.base_wiggle.max_speed_m_s` e das
velocidades específicas de cada etapa da rebolada. O timeout do movimento reto
acompanha sua velocidade configurada. O movimento
para em caso de cancelamento, odometria inválida/desatualizada, tempo excedido
ou desvio lateral/angular. Se a preparação falhar com a base recuada, a ação
é abortada sem repetir automaticamente uma pegada com a detecção anterior.

O movimento reto da base (`run_base_linear`), tanto na SH quanto na saída das
áreas, usa escala de desaceleração de 0,1 s: busca a velocidade configurada
e reduz o comando perto do destino, conforme a distância restante.

Se o MoveIt falhar com código `99999` antes de fechar a garra, a coleta
frontal retorna a `home` antes de solicitar a recuperação da base. Só depois
desse retorno a missão pode preparar `detect_apriltags` e repetir a detecção.
Se o retorno a `home` falhar, a recuperação é interrompida.
O Z do TCP é o topo da tag menos metade de `cube_size_m`, acrescido de
`grasp_z_offset_m`. O Y do TCP é o Y detectado mais `grasp_y_offset_m`;
um offset positivo traz o alvo para o lado do robô.
O alvo de pegada restringe somente a posição do TCP e
`link3_to_link4_deg` e `link4_to_link5_deg`, ambas com
`joint_tolerance_deg`, sem orientação cartesiana obrigatória,
ponto intermediário de aproximação ou restrições de trajeto. O MoveIt calcula
livremente a rota até esses alvos. `yaw_offset_deg` não tem função na pegada
frontal e foi removido de `pickup.shelf_front`; permanece na coleta superior,
onde gira a orientação calculada a partir da tag. `approach_height_m` também
é usado somente na estratégia superior.

`pick_shelf_front_ready` no SRDF define a pose inicial ajustável da SH.
Na ida e na volta, sua junta `link4_to_link5` é sobrescrita pelo valor de
`pickup.shelf_front.link4_to_link5_deg`; as demais juntas mantêm os valores
do SRDF. Essa cópia não altera a definição original do estado.
Calibre essa pose e o offset Z no robô; o planejamento precisa
encontrar soluções para os alvos. A prateleira precisa estar na Planning Scene para
verificação de colisão de todos os elos. Nenhum teste físico foi executado.

`place_on_table` sempre posiciona a câmera e solicita uma única sessão de
`/vision/analyze_scene` com a superfície da mesa e, se a flag estiver ativa,
com as AprilTags. A superfície é obrigatória; a flag controla as tags mesmo
que `vision_detectors.place_on_table` contenha `apriltags`. A grade nasce diretamente
dos limites `search_x_min_m`, `search_x_max_m`, `search_y_min_m` e
`search_y_max_m`, usando `search_step_m`; a altura do TCP é calculada por
`(ws_height_cm + tcp_release_offset_cm) / 100`. Os candidatos válidos para o
alcance são embaralhados antes da busca. Em cada candidato, a busca testa
`free_space_preferred_yaw_deg` e depois `free_space_alternate_yaw_deg`. A área
ocupada pela garra é um retângulo
orientado, com meias dimensões `free_space_half_extent_x_m` e
`free_space_half_extent_y_m`; os eixos desse retângulo giram junto com o yaw.
Primeiro, `free_space_preferred_padding_m` é somado aos quatro lados. Se nenhum
candidato passar, a busca tenta novamente com `free_space_min_padding_m`, que
nunca é removido e representa a folga obrigatória.
As AprilTags, exceto a do objeto na garra, são testadas contra esse retângulo.
O footprint externo de cada container é incluído como outro retângulo orientado
pelas detecções. Contornos completos e cortados pela borda da imagem usam o
mesmo retângulo externo estimado durante a busca de espaço livre.
A busca usa uma grade delimitada por `search_x_min_m`, `search_x_max_m`,
`search_y_min_m` e `search_y_max_m`. Essa grade é recortada pela faixa circular
centrada em `reach_center_x_m/reach_center_y_m`: pontos abaixo de
`reach_min_radius_m` (CP) ou acima de `reach_max_radius_m` (CL) são descartados.
Os candidatos alcançáveis são embaralhados antes dos testes; se nenhum candidato
for livre, a action retorna `NO_FREE_SPACE` sem iniciar o depósito.

`place_in_container` usa uma sessão combinada de visão, escolhe a única
detecção da cor solicitada e solta o objeto no centro do contorno externo. O TCP
usa X/Y da detecção com os offsets do perfil. Sua altura é
`ws_height_cm / 100 + external_height_m + reference_offset_xyz[2]`, sem usar o
Z visual. O objetivo MoveIt restringe a posição do TCP e mantém a junta
`link4_to_link5` em −90° com tolerância de ±5°, sem impor orientação cartesiana
ao TCP. Também limita `link3_to_link4` ao máximo configurado em
`placements.container.link3_to_link4_max_deg` (−10° por padrão). A orientação
neutra em `placed_pose` não representa o ângulo real
alcançado. O braço vai diretamente à pose de soltura, sem aproximação. Após
abrir a garra, volta diretamente para `detect_apriltags`, sem pose de recuo. A
action rejeita ausência, duplicidade e geometria inválida antes do movimento ao
destino. A abertura interna não é medida pelo detector; conferir no robô se a
pose central e a altura permitem a queda do cubo.
Uma detecção parcial na borda também pode ser escolhida como destino; o
feedback informa a incerteza XY estimada antes do movimento. O perfil
`placements.container` define os limites de sobreposição do ajuste e
incerteza XY para aceitar essa pose parcial como alvo.

Os demais depósitos cartesianos elevam o braço após liberar o objeto e então
seguem para `detect_apriltags`. O retorno para `home` fica a cargo de
`PrepareManipulator` no modo `NAVIGATION`, evitando o desvio por `home` quando a
próxima operação também acontece na mesa.

O servidor aceita somente uma operação por vez e propaga cancelamento para o
goal ativo do MoveIt ou do detector. Após cancelar, o braço permanece parado;
nenhum movimento automático de recuperação é iniciado. O servidor não possui
inventário nem cliente do `mission_manager`. O tópico `/mission/state` é uma
saída exclusiva do gerenciador e usa durabilidade `transient_local`.

## Execução

O servidor também pode ser iniciado sem o `mission_manager`; nesse caso o
chamador assume integralmente as verificações de segurança e deve preencher
todos os campos das actions. Inicie o MoveIt, a câmera e o detector de
AprilTags. Depois:

```bash
ros2 launch manipulation manipulation.launch.py
```

Coleta do objeto 5 sobre a mesa:

```bash
ros2 action send_goal manipulation/pick interfaces/action/PickObject \
  "{tag_id: 5, profile: tabletop, ws_height_cm: 12.5}" --feedback
```

Armazenamento e retirada dos compartimentos calibrados:

```bash
ros2 action send_goal manipulation/store interfaces/action/StoreObject \
  "{slot_id: left}" --feedback
ros2 action send_goal manipulation/retrieve interfaces/action/RetrieveObject \
  "{slot_id: left}" --feedback
```

Para o compartimento direito, use os mesmos comandos com `slot_id: right`:

```bash
ros2 action send_goal manipulation/store interfaces/action/StoreObject \
  "{slot_id: right}" --feedback
ros2 action send_goal manipulation/retrieve interfaces/action/RetrieveObject \
  "{slot_id: right}" --feedback
```

Toda retirada começa pela pose de observação `detect_apriltags`, configurada
em `pickup.tabletop.observation_state`, antes de entrar no compartimento.
Na retirada, `safe_state` é a pose segura de entrada e saída, enquanto
`retrieve_state` é a pose baixa onde a garra alcança o objeto. Para o
compartimento `left`, a sequência completa é `detect_apriltags` → (`safe_cube_left` + `pre_grip`, juntos) →
`pick_cube_left` → fechar em `grip` → `safe_cube_left`. No lado direito, a
mesma lógica usa `safe_cube_right` e `pick_cube_right`. Braço e garra usam
um único goal do grupo MoveIt `arm_gripper`; a descida aguarda o término dos dois. O armazenamento usa
`safe_state` antes de ir a `store_state` (`deposit_cube_left/right`) para liberar
o objeto e passa novamente por `safe_state` antes de voltar a `detect_apriltags`.
Quando prepara uma retirada imediata, esse retorno à pose segura já prepara
a garra em `pre_grip`. `home` fica
para a preparação da navegação da base.

Depósito em uma pose explícita do TCP (`arm_base_link`):

```bash
ros2 action send_goal manipulation/place_at_pose interfaces/action/PlaceAtPose \
  "{release_pose: {header: {frame_id: arm_base_link}, pose: \
    {position: {x: 0.20, y: 0.0, z: 0.10}, orientation: {w: 1.0}}}}" \
  --feedback
```

Interface para depósito automático em mesa:

```bash
ros2 action send_goal manipulation/place_on_table interfaces/action/PlaceOnTable \
  "{ws_height_cm: 12.5}" --feedback
```

O campo `use_fallback_pose` é reservado ao `mission_manager`: após esgotar as
posições de observação, ele mantém a action `PlaceOnTable`, ignora uma nova
análise da cena e usa a posição padrão com o perfil normal de depósito na mesa.

`placements.table.lateral_wall_margin_m` limita a busca pelas paredes laterais
(0 desativa; configurado inicialmente em 0,10 m, a calibrar para a garra/objeto).
O `mission_manager` envia `left_wall_distance_m` e `right_wall_distance_m` usando
o LiDAR do último alinhamento `FollowWall`, convertido da borda para o centro
do robô. Zero indica distância desconhecida: mantém-se o limite configurado
desse lado. Com a montagem atual do braço, esquerda corresponde a +X:
`x_max = min(search_x_max_m, left_wall_distance_m - margem)` e
`x_min = max(search_x_min_m, margem - right_wall_distance_m)`.
Os limites são locais à action; o perfil original não é alterado. Uma região
vazia ou um fallback em x=0 fora dos limites impede o depósito. Esta proteção
usa a última leitura do alinhamento e pressupõe ausência de deslocamento
lateral posterior. A margem deve incluir a extensão da garra/objeto até a
parede, pois os limites se aplicam ao centro do depósito.

Interface para depósito em contêiner:

```bash
ros2 action send_goal manipulation/place_in_container \
  interfaces/action/PlaceInContainer \
  "{ws_height_cm: 12.5, container_color: 1}" --feedback
```

Empilhamento sobre o cubo cuja AprilTag é 5:

O `mission_manager` usa `StackObject.require_alignment` para solicitar somente
a localização do apoio antes de mover a base. A action retorna
`RECOVERY_ALIGNMENT_REQUIRED` e a pose detectada, sem mover à soltura nem abrir
a garra. Após o alinhamento, o gerenciador envia `require_alignment: false`, e a
action detecta novamente antes de empilhar. Comandos diretos mantêm o padrão
`require_alignment: false` e executam o stack normalmente.

A tolerância de inclinação na soltura é configurada em
`placements.stack.tilt_tolerance_deg` no `config/profiles.yaml`, em graus.
Por exemplo, `5.0` permite até 5 graus de inclinação nos eixos X e Z da
restrição de orientação. Omitir o campo ou usar `null` mantém o padrão
de 0.20 radianos (aproximadamente 11.46 graus). O valor deve ficar entre 0 e 180.
A aproximação e a retirada mantêm a tolerância de inclinação de 35 graus,
e a tolerância de giro (yaw) permanece com o padrão global de 5 graus.

Nos depósitos que usam aproximação e recuo por pose (`stack`, `table` e
`explicit_pose`), `approach_height_m: 0` pula o movimento de aproximação
elevada e segue diretamente à pose de soltura. `retreat_height_m: 0` pula a
elevação após soltar e segue ao retorno para `detect_apriltags`. Cada campo
pode ser zerado independentemente; a elevação pulada não publica feedback
de retirada. `APPROACHING` é publicado antes do primeiro movimento até o
destino, mesmo sem aproximação elevada; no contêiner, também precede o
movimento direto de depósito. Assim, `OBSERVING` acompanha a busca e a tela
troca para o depósito antes de abrir a garra. Valores negativos não são aceitos.

Em `stack` e `place_on_precision_table`, a referência encontrada já gera
`APPROACHING` antes do cálculo da pose do braço, quando o alinhamento já
permite executar o depósito. Uma tentativa que apenas solicita alinhamento
mantém `OBSERVING`. Na PP, a verificação de cavidade livre continua ocorrendo
antes do cálculo da pose de depósito; referência ausente ou cavidade ocupada
mantêm `OBSERVING`. O fallback válido de stack por pose anterior também
seleciona o rosto de empilhamento antes do planejamento do braço.

```bash
ros2 action send_goal manipulation/stack interfaces/action/StackObject \
  "{support_tag_id: 5, ws_height_cm: 12.5}" --feedback
```

Depósito na prateleira fixa:

```bash
ros2 action send_goal manipulation/place_on_shelf interfaces/action/PlaceOnShelf \
  "{}" --feedback
```

O perfil `shelf` está habilitado e usa `place_on_shelf_high` no SRDF. Essa
pose contém valores **fictícios** em radianos: substitua-os pela calibração
antes de executar no robô. A action não recebe altura nem pose de destino. Após liberar o objeto, retorna
diretamente à pose de observação `detect_apriltags`, sem passar por `home`.
Os compartimentos internos `left` e `right` mantêm suas poses medidas no SRDF.

### Depósito na mesa de precisão (PP)

A ação `manipulation/place_on_precision_table` (`interfaces/action/PlaceOnPrecisionTable`)
recebe `reference_tag_id`: a AprilTag fixa que referencia a cavidade. O perfil
`placements.precision_table`, em `config/profiles.yaml`, configura o depósito:

```yaml
precision_table:
  strategy: tag_relative
  enabled: true
  calibrated_reference: true  # Somente após medir e validar o offset real.
  reference_offset_xyz: [0.03, -0.04, 0.0]  # XY em metros; Z ignorado.
  tcp_release_offset_cm: -1.25  # Ajuste da altura de soltura, em centímetros.
  yaw_offset_deg: 0.0
  approach_height_m: 0.08
  retreat_height_m: 0.08
```

A pose detectada é transformada para `arm_base_link`. A pose de soltura do TCP é
`XY_tag + offset_X × eixo_X_tag + offset_Y × perpendicular_para_robô`.
O eixo X acompanha o yaw completo detectado, sem normalização. O sentido da
perpendicular é escolhido pela posição da tag em relação à origem XY de
`arm_base_link`: Y positivo seleciona o lado mais próximo do robô, Y negativo
seleciona o oposto, independentemente de a tag estar girada 180°.
Por exemplo, `[0, 0.065, 0]` desloca 6,5 cm perpendicularmente ao X da tag
para o lado do robô. Se a perpendicular for tangente à direção do robô,
os dois lados ficam à mesma distância. A distância configurada é preservada;
um offset que ultrapasse o robô pode deixar o destino mais distante que a tag.
A verificação de cavidade ocupada usa esse mesmo destino rotacionado.
O Z de soltura é fixo em relação à mesa:
`Z_chão_em_arm_base_link + (ws_height_cm + tcp_release_offset_cm) / 100`, em metros.
`ws_height_cm` é a altura sobre o chão; o TF de `floor_frame` (padrão:
`base_footprint`) para `arm_base_link` desconta a altura da base do braço.
Sem esse TF, o depósito é recusado. O Z de soltura é independente do Z
detectado da tag e do componente Z de `reference_offset_xyz`. Configure
`tcp_release_offset_cm` no perfil PP para ajustar a altura do TCP com o objeto
preso. O yaw da tag somado a `yaw_offset_deg` é normalizado para o equivalente
mais próximo de zero da garra, entre −45° e +45°, usando a simetria de 90° do
cubo. Aproximação e retirada usam as alturas do perfil PP.

O depósito exige `calibrated_reference: true`. Calibre a relação entre a tag e
a pose de soltura antes de habilitar depósitos reais; use `false` enquanto a
calibração estiver pendente. Essa calibração é independente do stack. Uma tag
ausente não permite a soltura.

```bash
ros2 action send_goal manipulation/place_on_precision_table interfaces/action/PlaceOnPrecisionTable \
  '{reference_tag_id: 42, ws_height_cm: 15.0, require_alignment: false}'
```

O Mission Manager usa `require_alignment: true` na primeira chamada, alinha a
base a partir da pose detectada e solicita uma nova detecção antes do depósito.
Com `use_front_place: true`, o perfil `placements.precision_table_front` configura
o depósito frontal independentemente da coleta SH e do depósito superior PP:

- `reference_offset_xyz`: XY local à tag, na mesma convenção do perfil PP padrão.
- `tcp_release_offset_cm`: Z do TCP = chão via TF + (altura PP + offset) / 100.
  O valor inicial de 2,1 cm corresponde ao centro de um cubo de 4,2 cm.
- `named_state`: pose baixa de preparação e recolhimento.
- `link3_to_link4_deg`, `link4_to_link5_deg`, `joint_tolerance_deg`: restrições
  frontais das juntas na soltura.
- `base_wiggle`: rebolada própria desse modo antes de abrir a garra.

A sequência é `home` → pose baixa → alvo com `restricoes_de_pegada_frontal`
→ abrir garra → pose baixa → observação padrão. Não há recuo da base nem
soma automática de offsets do pick SH. As alturas de aproximação/retirada
superior não são usadas. A verificação de ocupação continua ativa.
O Mission Manager seleciona esse perfil para cubos vindos da SH e mantém a
análise pós-depósito, a verificação de encaixe/inclinação e a correção padrão PP.

A seleção de detectores é `vision_detectors.place_on_precision_table: [apriltags]`.


### Armazenamento seguido de retirada imediata

`StoreObject` aceita `prepare_retrieve: true` para terminar com o braço em
`safe_state` do compartimento e a garra em `pre_grip`. Uma retirada imediata do
mesmo slot usa essa preparação para seguir a `retrieve_state`, fechar a garra
e retornar a `safe_state`, sem passar por `detect_apriltags` entre as actions.
Qualquer outra operação invalida a preparação. O valor padrão `false` mantém o
armazenamento independente com retorno a `detect_apriltags`.

O Mission Manager usa essa opção nos pares consecutivos `store → retrieve`.
Em missões PP, cada coleta exige esse ciclo antes do depósito para padronizar a
posição do cubo na garra.

### Rebolada da base antes da soltura na PP

`placements.precision_table.base_wiggle` configura uma oscilação circular
temporizada da base, depois de atingir a pose de soltura e antes de abrir a
garra. O braço mantém a pose e a garra permanece fechada durante o movimento.

```yaml
base_wiggle:
  enabled: true
  cycles: 2
  period_s: 2.0
  max_speed_m_s: 0.1
  settle_s: 0.3
  rate_hz: 30.0
  sequence:
    - radius_m: 0.003
    - radius_m: 0.006
      cycles: 1
      period_s: 1.5
    - radius_m: 0.01
      settle_s: 0.5
```

`sequence` aceita N etapas, executadas na ordem da lista. Cada etapa pode definir
`radius_m`, `cycles`, `period_s`, `max_speed_m_s`, `settle_s` e `rate_hz`.
Parâmetros omitidos em uma etapa herdam os valores do bloco `base_wiggle`.
A garra só abre depois da última etapa e de sua pausa. A lista deve ser não
vazia; `enabled: false` desativa toda a sequência. O formato anterior sem
`sequence` continua executando uma única rebolada com os parâmetros do bloco.
O feedback informa a etapa atual e a quantidade total.

A amplitude cresce suavemente e diminui até zero. São publicados comandos
`TwistStamped` em `base_motion.cmd_vel_topic: /cmd_vel`, usando
`base_motion.command_frame: base_footprint`. A duração é `cycles * period_s`,
por etapa, seguida de velocidade zero e uma pausa de `settle_s`.
A duração total é a soma de `cycles * period_s + settle_s` das etapas com ciclos
positivos. `cycles: 0` pula a etapa sem movimentar a base nem aguardar `settle_s`.
No bloco comum, zero é herdado pelas etapas que não sobrescrevem `cycles`.
Se a velocidade nominal exceder `max_speed_m_s`, toda a trajetória é escalada
uniformemente; nesse caso, o raio comandado também diminui.

Não há leitura de odometria nem verificações de movimento inicial, velocidade
medida, acompanhamento, deslocamento, retorno, orientação ou assinantes do
tópico. O término depende apenas do tempo; o retorno físico à posição inicial
não é confirmado. Os parâmetros antigos de feedback são aceitos e ignorados.
As verificações de configuração se limitam a tipos e valores utilizáveis.

A parada em velocidade zero é enviada ao terminar, cancelar ou falhar. O
cancelamento padrão da action continua ativo e impede a abertura da garra.
Não há controle de força nem ajuste automático de Z. Para desativar a etapa,
use `enabled: false`. Durante a rebolada, a manipulação controla a base;
o fluxo normal do Mission Manager não executa FollowWall simultaneamente.


Empilhamento com tag de apoio ausente: o primeiro depósito exige a detecção de
`support_tag_id`. Nos próximos cubos da mesma pilha, o manager envia a última pose
de soltura confirmada apenas quando o apoio é o último cubo depositado e a base
está na mesma posição. A tag continua sendo consultada; se não for encontrada,
o depósito usa a pose anterior somada a `placements.stack.missing_tag_offset_xyz`
em `config/profiles.yaml`. O offset é `[x, y, z]`, em metros nos eixos de
`arm_base_link`; o padrão `[0.0, 0.0, 0.042]` sobe um cubo de 42 mm. A orientação
anterior é preservada. Cada depósito confirmado atualiza a pose, de modo que
faltas consecutivas da tag acumulam o offset. Erros de percepção ou movimento
continuam sendo reportados. Comandos diretos de `StackObject` só habilitam esse
fallback ao fornecer `has_previous_placed_pose` e `previous_placed_pose`.

Após atualizar `StackObject.action`, recompile `interfaces`, `manipulation` e
`mission_manager` em todos os computadores que utilizam essa action e reinicie
os nós com o ambiente atualizado.

### Recuperação de movimentos

`recovery_max_attempts: 2` em `config/manipulation.yaml` limita o total de
execuções de cada movimento, incluindo a primeira. Falhas terminais do MoveIt
repetem somente o movimento que falhou; esgotado o limite, a action retorna a
falha para o gerenciador tratar. Etapas físicas anteriores não são reiniciadas.
O tratamento de reposicionamento de pick antes da pegada permanece disponível.

A espera pelo servidor também tem esse limite de tentativas, cada uma com
`moveit_server_timeout_s`. Aceitação e resultado dos movimentos usam
`moveit_action_timeout_s: 120.0`. Movimento enviado sem resultado confirmado
solicita cancelamento e sinaliza efeito incerto; não reenvia o objetivo nem
autoriza novas movimentações automáticas da missão.

Durante uma repetição, `/manipulation/motion_recovery` publica o erro; uma string
vazia indica o término. Essa sinalização não suspende o timeout da missão.
Cancelamento continua disponível.

`container_deposit_y_min_m: -0.30` e `container_deposit_y_max_m: -0.10` delimitam
Y do alvo de soltura em `arm_base_link`, em metros, incluindo o offset do perfil.
As bordas são inclusivas. Somente detecções da cor solicitada dentro dessa faixa
participam da seleção. Sem candidato válido, retorna `NO_FREE_SPACE` antes de
enviar o movimento ao contêiner. Ajuste a faixa à calibração de alcance do robô.

O gerenciador mantém a busca em outras posições quando a análise não encontra
contêiner válido. Se a cena já foi analisada sem esse contêiner, procura nos
outros pontos. Ao encontrar um alvo válido, tenta o depósito. Se esse movimento
falhar com o cubo confirmado na garra, centraliza a base usando a observação do
contêiner (o mesmo alinhamento usado nas entregas seguintes), analisa novamente
e tenta depositar. `operation_max_attempts: 2` limita essas tentativas por ponto;
esgotado o limite, continua a busca pelos pontos ainda não examinados, incluindo
as fases de segurança e iluminação. Somente ao esgotar a busca usa o fallback
calibrado da mesa, registrado como falha de destino. Efeito físico incerto
interrompe o fluxo antes de qualquer repetição ou fallback.

Os limites do movimento e da recuperação da missão são independentes: no padrão,
cada análise permite até duas execuções do movimento; a recuperação permite até
duas tentativas de depósito antes de avançar a outro ponto da busca.
