Exports reais de equipe do `atwork_commander`, branch
`feat/contrato-yaml-2026`, commit `4b4a0b1`, contrato v3, seed 42 para cada uma
das sete provas. Metaarena schema 6, zona de empilhamento na WS_4. Gerados com `mission_manager/config/metaarena.json`.

Os testes de contrato importam, otimizam e validam os planos com distâncias
unitárias, sem depender do Commander instalado nem de um servidor Nav2.
Os testes existentes do adaptador verificam mensagens ROS e cache de distâncias.

Para regenerar a partir da raiz do workspace (um comando por prova):

```bash
python3 src/atwork_commander/main.py \
  --metaarena src/cbr_work/mission_manager/config/metaarena.json \
  gerar FINAL --seed 42 --saida /tmp/commander
```

Copie somente `*_equipe.yaml` para esta pasta; o arquivo do juiz não é uma
entrada do planejador.
