# Bancada de testes CBR

Painel local em português para registrar manualmente missões completas por
**missão + seed**, calcular a pontuação e acompanhar os resultados. Não importa
ROS no processo da interface, não movimenta o robô e funciona sem internet depois
da instalação. A geração opcional de planos chama o ROS 2 instalado por CLI.

## Iniciar

Neste workspace as dependências já foram instaladas no ambiente virtual da raiz:

```bash
cd ~/ros2_ws
bash src/cbr_work/tools/robot_test_dashboard/run.sh
```

Abra **http://127.0.0.1:8501**. Encerre com `Ctrl+C` no terminal.
O servidor escuta somente o notebook. Não é necessário executar `colcon build`
nem iniciar o robô.

Para instalar em outro notebook, use Python 3.12 e um ambiente próprio:

```bash
cd ~/ros2_ws/src/cbr_work/tools/robot_test_dashboard
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
bash run.sh
```

O script procura primeiro `.venv` do painel, depois `.venv` do workspace.
Também aceita `ROBOT_TEST_PYTHON=/caminho/absoluto/python`. As versões de pandas
e PyArrow foram fixadas para funcionar com o NumPy 1.x do workspace ROS.

## Fluxo do painel

A navegação acompanha o trabalho da bancada: **Preparar missão**, **Registrar
resultado**, **Histórico**, **Estatísticas** e **Configurações**. Cada tela tem
uma finalidade; a ficha não aparece mais acrescentada ao Histórico. A barra de
etapas mostra preparar, registrar e revisar.

### 1. Preparar missão

A tela inicial abre em **Gerar por seed**. Escolha **Prova** e **Seed desejada**
e clique em **Gerar cenário e plano**. O planejamento é preparado automaticamente;
a tela informa quando está pronto. Os decoys ficam em **Opções desta geração**.
Caminhos, parâmetros e limites ficam em **Configurações**, fora da rotina de uso.

O resultado aparece automaticamente com a missão, seed, rota e quantidade de
objetos. **Conferir objetos e destinos** distingue mesa, contêiner azul/vermelho,
slot PP e referência de empilhamento. A ordem dos cubos da pilha é livre.

Clique em **Salvar plano e registrar teste** para concluir a preparação em uma
única ação: o plano é publicado na pasta configurada e uma ficha é aberta com
os arquivos exatos anexados. O nome e o `plan_id` seguem a prova:

| Prova | Arquivo |
|---|---|
| BMT | `1_basic_manipulation_test.yaml` |
| BTT1 | `2_basic_transportation_test_i.yaml` |
| BTT2 | `3_basic_transportation_test_ii.yaml` |
| AMT | `4_advanced_transportation_test.yaml` |
| ATT1 | `5_advanced_transportation_test_i.yaml` |
| ATT2 | `6_advanced_transportation_test_ii.yaml` |
| FINAL | `7_final_test.yaml` |

A tela informa que o plano anterior da prova será substituído. Na pasta padrão,
o painel também atualiza o pacote instalado, se disponível, permitindo ao
executor usar o plano sem recompilar. O arquivo original da geração é preservado.
Para usar o plano sem ficha, abra **Usar somente o plano, sem registrar teste**.
Downloads e logs ficam em **Arquivos e diagnósticos**.

**Gerações anteriores** mostra prova, seed, data e um identificador de execução.
A situação aparece no acompanhamento da geração selecionada. Não exibe um
resultado antigo como se tivesse sido gerado com os campos atuais. Falhas
preservam arquivos e logs; consulte o diagnóstico, ajuste a configuração e tente
novamente. Fechar a aba não interrompe uma geração em andamento.

Em **Importar cenário**, envie `*_equipe.yaml`, confira a seed e clique em
**Gerar plano do cenário importado**. O planejamento usa o YAML enviado, sem
regenerar o cenário no Commander. Ao terminar, as mesmas opções **Salvar plano e
registrar teste** e **Salvar apenas o plano** publicam o arquivo da prova na
pasta configurada (e no pacote instalado, quando aplicável).

Para registrar uma execução anterior, abra **Registrar teste já executado, sem
gerar plano**, anexe opcionalmente o plano usado e clique em **Registrar teste
com estes arquivos**. Essa opção abre a ficha sem publicar o plano no executor.

### 2. Registrar resultado

A ficha abre diretamente na tela **Registrar resultado**, com resumo de pontos,
tarefas realizadas e tempo acumulado. As abas separam o trabalho:

- **Resultado:** tempo em segundos e resultados por cubo. As tarefas começam
  marcadas; desmarque as falhas. Chegadas às áreas, alteração em lote, data,
  limite, observações e reinício ficam em grupos próprios. Perfect Run fica
  nessa primeira aba: **Automático** acompanha tarefas, incidentes e tempo;
  **Manual** libera a alteração. Logo abaixo das opções, alinhado à esquerda,
  o checkbox mostra o estado atual e fica desabilitado no modo automático.
- **Incidentes:** registre o ocorrido, com área/objeto e observação. Decisões
  excepcionais ficam recolhidas. O reinício por colisão grave continua automático
  quando essa decisão é selecionada.
- **Revisão:** confira o cálculo, resolva pendências, confirme a revisão e use
  **Finalizar teste**. O controle de Perfect Run fica na aba Resultado; as
  interpretações do cálculo continuam disponíveis em **Regras de pontuação**.

Cada resultado é independente: uma queda não apaga uma captura já realizada.
O reinício descarta os pontos da tentativa e preserva seu tempo, e continua
exigindo confirmação. Uma anulação no Histórico também exige confirmação e motivo.

Campos salvam automaticamente ao confirmar a alteração (Enter ou perda de foco
em textos). Incidentes e exceções salvam ao enviar o formulário. **Salvo
automaticamente** indica a revisão atual. Mudar de tela preserva a ficha; use
**Continuar teste aberto** para voltar. A URL do resultado identifica o teste e
permite retomá-lo após recarregar a página.

### 3. Consultar e comparar

**Histórico** exibe uma tabela de testes e filtros por prova, seed, situação e
período. Abra um rascunho para continuar; correções mantêm as revisões anteriores.
**Estatísticas** mantém comparações por missão e condições equivalentes. Apenas
registros finalizados e sem pendências entram nas comparações. No gráfico, o eixo X
numera os testes em ordem de realização. Passe o mouse sobre um ponto para ver
data, seed, pontuação e tempo; clique para consultar tarefas, incidentes,
observações e arquivos daquele teste. Duplo clique limpa a seleção.

### Configurar o ambiente uma vez

Em **Configurações → Arquivos e workspace**, defina Commander, Python,
metaarena, setup ROS, arena, mapa e destino dos planos. Em **Planejamento**,
configure objetivo, compartimentos e limites de busca. As alterações são salvas
neste computador. Os caminhos aceitam `~`, por exemplo `~/ros2_ws`.

O Commander padrão é `~/ros2_ws/src/atwork_commander`, branch
`feat/contrato-yaml-2026`, e a metaarena versionada é
`~/ros2_ws/src/cbr_work/mission_manager/config/metaarena.json`. Valores já salvos
têm prioridade. A geração exige o contrato de equipe v3, com posições, cores dos objetos
e referências PP/empilhamento explícitas.

O servidor é reutilizado entre seeds e não movimenta o robô. Mudar mapa, máscara
keepout, arena, setup ou parâmetros reinicia o planejamento; uma geração ativa
termina antes dessa troca. O cache de distâncias fica em
`data/generations/cache/`. As gerações ficam em `data/generations/<execução>/`,
ao lado do banco selecionado por `ROBOT_TEST_DB`.

O supervisor usa `/usr/bin/python3` com o setup ROS configurado. O limite de
busca vale após calcular as distâncias, com um limite adicional de 30 minutos
para inicialização e essa etapa. Se atingir os limites, aumente-os em
Configurações; um plano parcial não é publicado.

**Dados e backups**, ao final de Configurações, reúne exportação JSON/CSV e
restauração. As preferências e pastas de geração não entram no JSON de fichas;
os arquivos anexados a cada teste entram. O backup diário continua automático.

## Pontuação e interpretações

A versão atual é `CBR-2026-local-v5`, com a mesma composição de pontos da
planilha dos juízes do Commander (`atwork/planilha/formula.py`).

| Parcela | Valor |
|---|---:|
| Chegada a cada área ativa distinta, sem start/finish nem repetição | 100 |
| Identificação / captura / entrega correta por objetivo | 50 / 100 / 100 |
| Perfect Run | 30 por objetivo |
| Tempo restante, somente com Perfect Run | 1 por segundo, arredondado para cima |
| Queda / intervenção humana | −100 por ocorrência |
| Manipulação incorreta / deduzida / colisão leve | −50 por ocorrência |
| Navegação sem seguidor de linha | +20% da execução após descontos percentuais |
| Fita: uma / duas / três ou mais colisões | −5% / −10% / −25%, não cumulativos |
| Colisão grave com encerramento | −50% da execução |

A execução é **tarefas realizadas − penalidades fixas + ajustes excepcionais**.
O total é **execução × fator de colisão grave × (1 − percentual de fita) ×
(1 + bônus sem seguidor de linha) + Perfect Run + tempo**. O total é arredondado
para inteiro como no Excel e limitado a zero. Desclassificação zera o resultado.
Perfect Run e tempo ficam fora dos percentuais. Exemplo: 3.300 pontos de tarefas,
300 de Perfect Run e 600 de tempo, sem seguir linha, resultam em **4.860**.

Somente objetos cuja posição completa muda são objetivos. A comparação inclui
mesa, container, nível, slot e altura na pilha. No BMT, o quarto cubo que permanece
na mesa não pontua nem conta para Perfect Run. Arquivos anteriores ao contrato v3
não contêm essas posições; preservamos seus objetivos originais (exceto o cubo
imóvel do BMT, identificável pela área), sem inventar detalhes ausentes.

Perfect Run pode ser sugerido automaticamente quando todas as tarefas foram
realizadas dentro do limite e sem incidentes. A seleção manual do juiz prevalece,
como na planilha. Tempo só pontua com Perfect Run ativo. O tempo informado é por
tentativa; a soma inclui o tempo consumido antes de um reinício.

Colisão grave encerra a tentativa: encerrar com metade da execução ou reiniciar.
Há no máximo um reinício; somente os resultados e penalidades da última tentativa
entram na conta. Na segunda tentativa, colisão grave só permite encerrar.
Manipulação deduzida conta cada ocorrência registrada; use o processo para
identificar a captura ou entrega e evitar registrar o mesmo evento duas vezes.
Ajustes excepcionais continuam disponíveis e entram na execução antes dos percentuais.

Revisões antigas mantêm suas regras e pontuações originais. Para atualizar as
últimas fichas, preservando status, resultados, incidentes, uso de linha e decisão
de Perfect Run, execute (simulação por padrão):

```bash
python migrate_worksheet.py --report data/migrations/worksheet-v5-preview.json
python migrate_worksheet.py --apply --report data/migrations/worksheet-v5.json
```

A migração valida as contas anteriores, cria um backup SQLite consistente e
adiciona as novas revisões em uma única transação. O relatório JSON e o CSV ao
lado mostram o antes/depois de cada ficha. Uma nova execução não altera fichas
já migradas. Backups antigos continuam restauráveis.

## Histórico, comparações e recuperação

O SQLite fica por padrão em `data/tests.sqlite3`, versionado no Git com os testes,
suas revisões e as preferências do painel. Os cenários e planos anexados às fichas
já estão preservados no banco.
Assim, um clone já abre com os dados registrados, sem restaurar uma exportação.
As pastas `data/generations/` e `data/backups/`, logs, caches e arquivos temporários
ficam apenas no ambiente local, ignorados pelo Git.
Após registrar novos testes, inclua somente o banco no próximo commit.
`ROBOT_TEST_DB=/caminho/tests.sqlite3` permite escolher outro local.
Revisões são acrescentadas, nunca sobrescritas. Alterações simultâneas da mesma
ficha são recusadas: reabra o registro pelo Histórico para carregar a versão atual.

No Histórico, filtre missão, seed, situação e período. Consulte qualquer revisão,
baixe os YAMLs originais, retome rascunhos ou crie uma correção com justificativa.
Uma correção abre uma nova revisão como rascunho, retirando temporariamente o
registro das estatísticas até nova finalização. A anulação exige justificativa e
preserva todas as revisões anteriores; também é possível corrigir uma anulação.

As estatísticas usam apenas a revisão atual de registros finalizados e sem
pendências. Em **Resultados por missão**, escolha uma missão: indicadores,
evolução da pontuação, tempos e perdas pertencem somente a ela. O resumo padrão
reúne todas as seeds dessa missão. O filtro **Cenário comparável** permite limitar
os resultados à mesma seed, conteúdo semântico do cenário, limite e regras
completas. Comentários e formatação do YAML não alteram a identidade; mudanças
no conteúdo alteram. O desvio padrão exibido é populacional, e os tempos médios
consideram somente missões marcadas como concluídas.

A aba **Erros acumulados · todas as missões** reúne os erros de todas as missões
e seeds, independentemente do filtro da outra aba. Exibe ocorrências e testes
afetados por tipo de incidente, incluindo tentativas anteriores a um reinício.
Uma tabela separada soma os pontos perdidos por tarefas não realizadas,
penalidades e ajustes, considerando somente as tentativas que entram na pontuação.

O banco recebe um backup diário em `data/backups/`, usando a data de São Paulo
na primeira abertura do dia. Os backups locais ficam no mesmo disco: use a
exportação para guardar uma cópia em outro dispositivo.

Em **Histórico → Exportar ou restaurar histórico**:

- **JSON** preserva arquivos importados, regras, cálculo e todas as revisões.
  Para recuperar, importe esse arquivo pela mesma tela. A restauração é
  transacional, faz backup antes e combina os dados sem apagar os existentes.
  Revisões idênticas são ignoradas; conflitos cancelam toda a restauração.
- **CSV** exporta tabelas de revisões, tarefas e incidentes/ajustes para análise.
  Use JSON para restaurar o painel. Textos com prefixo de fórmula são escapados
  nos CSVs para abertura em planilhas.

Para recuperar diretamente um backup SQLite, pare o painel, preserve o banco atual
e copie o backup desejado para `data/tests.sqlite3` antes de reiniciar.

## Validação

```bash
cd ~/ros2_ws
.venv/bin/python -m pytest src/cbr_work/tools/robot_test_dashboard/tests -q
```

Os testes cobrem importação, independência dos resultados, deduções por processo,
limites de tempo, reinício, colisões graves, pendências, revisões, concorrência,
backups, restauração transacional, separação estatística e fluxos da interface
via [Streamlit AppTest](https://docs.streamlit.io/develop/api-reference/app-testing).
