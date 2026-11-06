# Revisão do fluxo da Bancada CBR

## Diagnóstico

Referências à implementação anterior à revisão:

- `app.py:76` — a criação de testes começa por upload, embora a operação comum seja gerar por seed.
- `generation_ui.py:37` — configuração de ambiente ocupa o mesmo fluxo da escolha de prova e seed.
- `generation_ui.py:90` — criar ficha e publicar plano são ações independentes; não fica claro qual vem primeiro.
- `generation_ui.py:64` — execuções antigas aparecem como nomes de diretórios, sem prova, seed ou situação.
- `app.py:232` — a ficha exige uma rolagem longa entre tarefas, incidentes, cálculo, finalização e reinício.
- `app.py:494` — o editor é acrescentado ao Histórico, misturando consulta e edição na mesma tela.
- `app.py:335` — exportação/restauração aparece antes da tarefa principal de consultar testes.

## Direção visual e de interação

Ferramenta de bancada para a equipe de robótica: priorizar a missão em preparação,
a seed e o resultado do ensaio. Uma ação principal por etapa; detalhes só quando
necessários. Usar controles nativos, rótulos explícitos, foco visível, nenhuma
animação decorativa e nenhuma fonte ou recurso de rede.

Tokens: fundo `#f2f5f7`, superfície `#ffffff`, texto `#183448`, texto secundário
`#506576`, ação `#006b60`, foco `#ad5900`. Tipografia Ubuntu/Noto Sans/sans-serif,
com números tabulares para resultados e tempo. Conteúdo alinhado à esquerda,
largura máxima 1180 px; colunas curtas que se reorganizam em telas estreitas.

```text
Navegação            Preparar missão
Preparar missão      Prova [FINAL]    Seed [3]
Registrar resultado  [Gerar cenário e plano]
Histórico            Estado da geração
Estatísticas         Resumo do cenário e da rota
Configurações        [Salvar plano e registrar teste]
                     Arquivos e diagnósticos (opcional)

Registrar resultado
FINAL / seed 3       Pontos | Tarefas | Tempo
Resultado | Incidentes | Revisão
Tarefas e tempo       Ocorrências      Cálculo e finalizar
```

A direção foi revista para evitar um painel decorativo: a hierarquia vem do
trabalho real (preparar, anotar, revisar), sem grades de cartões ou indicadores
que não ajudem a decidir o próximo passo.

Critérios de revisão: [Web Interface Guidelines](https://raw.githubusercontent.com/vercel-labs/web-interface-guidelines/main/command.md).
Conferir navegação por teclado, rótulos, contraste, estados vazios, carregamento,
erros com próximo passo e preservação dos rascunhos ao mudar de tela.

## Mudanças implementadas

- Preparação abre em geração por seed, com prova e seed como campos principais.
  Caminhos e limites têm uma tela de Configurações própria, sem iniciar o
  planejamento ao apenas consultar configurações.
- Após gerar: **Salvar plano e registrar teste** publica o arquivo e abre a ficha
  com o plano publicado anexado. A sequência comum passou de gerar, salvar plano
  e criar rascunho para gerar e usar a ação combinada.
- Resultado antigo só aparece quando selecionado em Gerações anteriores. A lista
  usa prova, seed, data e identificador de execução; o resultado mostra rota e destinos explícitos.
- Ficha dividida em Resultado, Incidentes e Revisão. O formulário de incidentes
  já está aberto na sua aba. Alteração em lote, reinício, dados e decisões
  excepcionais ficam em grupos próprios.
- Resumo de pontos, tarefas e tempo permanece no início da ficha. A revisão
  atualiza a indicação da etapa e mantém a confirmação antes de finalizar.
- Histórico com tabela de resultados e ação de continuar perto da seleção.
  O editor fica em sua própria tela. Exportação/restauração foi para Configurações.
- Navegação preserva a ficha; o endereço do resultado permite retomar o teste
  após recarregar. Fechar ficha e preparar próxima missão respeitam a navegação,
  sem reabrir o registro anterior pelo endereço.
- Foco visível, contraste dos textos auxiliares, alvos com nomes acessíveis e
  adaptação da grade de tarefas para telas estreitas. Tema e fontes sem novos
  recursos externos.

## Validação

- **90 testes automatizados aprovados**, incluindo publicação + criação da ficha,
  pontuação, autosave, incidentes, retomada por URL, troca de telas, fechamento do
  registro e preparação da próxima missão.
- Chrome real, banco e pasta de planos isolados: publicação, passagem ao editor,
  edição de tempo, marcação por teclado e recuperação após recarregar confirmados.
- Revisão visual em 1440 × 1000 e 390 × 844, sem rolagem horizontal nas telas
  verificadas e sem erros JavaScript. A aba Revisão acompanha a etapa atual.
- Arquivos de conferência em `/tmp/cbr-ux-preview/`; nenhum teste de publicação
  visual foi executado sobre a pasta de planos usada pelo robô.

Reiniciar o painel carrega o novo tema e todos os módulos da interface. O formato
persistido das fichas e as regras de pontuação continuam os mesmos.

Observação da checagem de acessibilidade por DOM: o seletor de data nativo do
Streamlit inclui um input auxiliar sem label próprio. O campo da aplicação tem
rótulo explícito; essa particularidade do componente merece uma revisão com
leitor de tela. A verificação funcional por teclado desta entrega cobriu a
seleção de geração e a marcação de tarefas, sem afirmar certificação WCAG.


## Correção da seleção durante a geração

A lista de histórico e o acompanhamento usam estados separados. O fragmento que
inicia uma geração atualiza o caminho de trabalho, sem alterar o valor de um
selectbox já criado com as opções da execução anterior. O acompanhamento recebe
o diretório validado como argumento, em vez de ler um valor de widget.

Os títulos da lista são estáveis durante a passagem de em andamento para pronto;
a situação fica no acompanhamento. Uma seleção corrompida pela interface anterior
é recuperada somente quando identifica uma geração existente sem ambiguidade.
Textos de exibição nunca são usados como caminhos.

A correção foi validada com **93 testes aprovados** e com um teste de navegador
que inicia uma geração com o histórico já renderizado, acompanha o estado em
andamento e chega ao resultado concluído pelo polling automático. O título ficou
estável e o diretório continuou correto, sem erros JavaScript ou de arquivo.

## Perfect Run na aba Resultado e estabilidade da ficha

O modo Automático/Manual e o checkbox de Perfect Run ficam na primeira aba,
antes da lista de objetos. Automático acompanha tarefas, chegadas, limite de
tempo e incidentes; Manual preserva a escolha explícita até voltar a Automático.
Uma ficha que já contém uma decisão manual apresenta esse modo ao reabrir.

Os callbacks aplicam mudanças nos resultados antes de recalcular o Perfect Run,
sem atraso de uma interação. O resumo e a indicação de salvamento possuem áreas
reservadas, e a ficha atualiza em um fragmento próprio. Isso evita reconstruir a
página inteira e deslocar os controles ao mudar a pontuação.

Validação: **95 testes aprovados**. No Chrome, a mudança de tarefa atualizou o
Perfect Run e a pontuação com variação medida de **0 px** na rolagem e na posição
do controle. Também foram verificados tempo, incidentes, seleção manual, retorno
ao automático e recarga da página, sem erros JavaScript. Evidências em
`/tmp/cbr-perfect-check/`.


## Resumo persistente durante a edição

A reserva de altura não impedia o conteúdo de piscar: o editor ainda emitia
`st.empty()` e só preenchia o resumo e o aviso de salvamento ao final da ficha.
Os placeholders foram removidos. Callbacks atualizam os dados antes do render;
pontuação e persistência são calculadas primeiro, e métricas e status são
emitidos diretamente, uma vez, na mesma posição da árvore da interface.

O teste opcional `tests/test_summary_stability_browser.py` verifica a identidade
dos elementos do resumo, as três métricas, o status de salvamento e a posição
do controle durante uma edição real no Chrome. Ele reproduziu remoções e um
resumo temporariamente vazio no código anterior, e passou com a correção. Assim,
a validação cobre a continuidade dos elementos, além da altura e da rolagem.

Os testes funcionais também conferem que resumo, revisão salva e metadados
refletem a primeira alteração, sem exigir outra interação. O teste de navegador
usa seu próprio servidor e banco temporário e requer Playwright e Chromium
(ou o Google Chrome instalado); ele é opcional na execução comum do pytest.


## Posição do checkbox de Perfect Run

A lógica usa Automático/Manual. O checkbox e seu rótulo ficam logo abaixo das
opções, alinhados à esquerda, na posição anteriormente ocupada pelo texto de
status. Em Automático ele mostra o estado calculado e permanece desabilitado;
em Manual fica habilitado e preserva a escolha. O controle deixa de ficar
isolado na coluna direita. O resumo persistente e o salvamento mantêm a correção
que evita remover e recriar os blocos durante a edição.

Validação: **99 testes aprovados** e conferência no Chrome do alinhamento à
esquerda, checkbox abaixo das opções, bloqueio em Automático, edição em Manual
e retorno ao estado automático. Prévia: `/tmp/cbr-perfect-aligned/perfect-run.png`.
