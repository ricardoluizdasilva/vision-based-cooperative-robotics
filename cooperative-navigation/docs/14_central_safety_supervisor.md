# V407.1 - Central Safety Supervisor

Data de consolidação: 2026-12-06.

## Objetivo

Implementar uma camada central de segurança entre
a perceção, o planeamento e os executores dos robôs.

## Componentes

- src/safety/models.py
- src/safety/states.py
- src/safety/validators.py
- src/safety/supervisor.py
- src/execution/models.py
- src/execution/interface.py
- src/execution/simulated.py
- src/execution/coordinator.py

## Configuração

- config/safety/safety_v407.json
- config/execution/executors_v407.json

## Estratégia

O supervisor opera segundo o princípio fail-closed.

A localização inválida, a perceção desatualizada,
os riscos geométricos e as falhas de comunicação
impedem novas autorizações de movimento.

A coordenação é sequencial.

## Máquina de estados

- INITIALIZING
- DISARMED
- READY
- EXECUTING_THYMIO
- EXECUTING_KEYESTUDIO
- STOPPING
- FAULT
- COMPLETED

As falhas bloqueiam novas autorizações.

A recuperação automática não é permitida.

## Contrato dos executores

Thymio V308:

- Impulsos locais fixos de 500 ms.
- Combinações de motores predefinidas.
- Confirmações ACK e DONE.
- Paragem de emergência com bloqueio da sessão.

Keyestudio V404:

- Duração configurável.
- Limite inicial experimental de 100 ms.
- Duty cycle máximo de 30%.
- Heartbeat e watchdog.
- Confirmação através do estado do executor.

## Resultados

| Experiência | Resultado |
|---|---|
| EXP24C - Supervisor | 31/31 |
| EXP25 - Perceção real | 3/4 sequências completas |
| EXP26A - Executores | 26/26 |
| EXP26B - Integração | 12/12 |
| Regressão completa | 69/69 |

Tempo de regressão: 0.019 segundos.

A tentativa interrompida da EXP25 demonstrou
o bloqueio perante uma localização inválida.

## Reprodução

    conda activate thymio
    python -m unittest discover -s tests -v

## Evidências

- evidencias/seguranca/logs/
- evidencias/seguranca/metricas/

## Limitações

Os executores utilizados nesta baseline são simulados.

O temporizador e o watchdog simulados dependem
de chamadas explícitas aos métodos de monitorização.

A correspondência entre o movimento geométrico
autorizado e os comandos físicos ainda não foi
validada.

A atualidade da publicação JSON não comprova
a atualidade efetiva da aquisição da imagem.

A deteção intermitente das referências fixas
continua a limitar a disponibilidade operacional.

A validação dos centros cinemáticos, das orientações,
das posições dos objetos e das regiões de movimento
continua pendente.

Não existe ainda validação da concorrência real,
da latência de comunicação ou da paragem mecânica.

## Estado

PASS_SIMULATION_VALIDATION

NAVIGATION AUTHORIZED: FALSE

## Próxima versão

V407.2 - Thymio Physical Adapter.
