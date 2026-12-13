# V403 — Relatório de validação experimental

**Data:** 4/12/2026. **Método:** consolidação de outputs de terminal e observações físicas do operador. Os testes não foram repetidos pelo autor desta documentação. PASS designa apenas o critério e condições testados.

## 1. Infraestrutura e recuperação

| Observação | Resultado |
|---|---|
| Wi-Fi após reinício, 20:05:29 | conectado, IPv4 192.168.1.184, -49 dBm, 5260 MHz |
| Taxa de ligação RX/TX | 433,3/433,3 Mbit/s, não throughput |
| Power save | OFF |
| NetworkManager / SSH | active/enabled ambos |
| Unidades falhadas | 0 |
| Temperatura | 35,5 °C |
| Throttling | 0x0 |
| Cold boot | não confirmado |

Pré-acionamento: 31,6 °C, 0x0, todos os 12 GPIO motores INPUT, GPIO0/1 HIGH e restantes LOW; nenhum consumidor registado nesses pinos; nenhum processo Python identificado; apenas SSH em escuta. Estes dados não garantem ausência de todas as fontes de atuação.

## 2. Inicialização segura em bancada

`test_motor_stop.py`: quatro PWM e oito sinais direção inicializados LOW, 12/12 verificações, observação 10 s, exit 0. Operador confirmou ausência de movimento. Após saída, `pinctrl` mostrou 12/12 OUTPUT LOW; 30,6 °C, 0x0. Sem medição elétrica independente.

## 3. Testes individuais e normalização

M1 a 20%/200 ms: solavanco; a 30%/200 ms: rotação parcial, extensão não quantificada; a 30%/1000 ms: aproximadamente uma volta (estimativa visual, não tacómetro). Não há resultado confirmado para 25%. A designação exata dos ensaios deve ser reconciliada com os logs originais M1 test01–04.

Condições consolidadas: 30%, 100 Hz configurados, 1000 ms, rodas suspensas.

| Motor | Posição confirmada | Forward observado | Reverse observado | Paragens |
|---|---|---|---|---|
| M1 | Traseira esquerda | Frente | Trás | 2/2 |
| M2 | Frente esquerda | Trás | Frente | 2/2 |
| M3 | Frente direita | Frente | Trás | 2/2 |
| M4 | Traseira direita | Trás | Frente | 2/2 |

4/4 rotação regular no forward; 8/8 sentidos e paragens confirmados; alimentação após reverse 0x0. Inversão de M2/M4 aplicada por software.

## 4. Testes combinados

| Teste | Pedido (ms) | Intervalo software (ms) | Desvio (ms) | Desvio relativo | Antes/depois | Resultado |
|---|---:|---:|---:|---:|---|---|
| T01 | 200 | 200,196 | +0,196 | 0,0980% | 0x0/0x0 | SOFTWARE PASS |
| T02 | 500 | 500,176 | +0,176 | 0,0352% | 0x0/0x0 | SOFTWARE PASS |
| T03 | 1000 | 1000,181 | +0,181 | 0,0181% | 0x0/0x0 | SOFTWARE PASS |

Desvio médio 0,1843 ms; máximo 0,196 ms. Operador observou as rodas a girar para a frente. Paragem física individualizada por ensaio combinado não foi explicitamente reportada; o estado lógico final LOW foi comprovado e posteriormente as cinco paragens do MotorController foram confirmadas. Os intervalos monotónicos não medem duração elétrica ou rotação real. Canais ativados sequencialmente, não simultaneidade rigorosa.

Pós-teste 20:32:08: 29,7 °C; 12 GPIO OUTPUT LOW; 0x0; sem linhas de aviso de tensão/throttling no excerto dmesg; Wi-Fi -53 dBm, 433,3 Mbit/s RX/TX. Durante monitorização: 31,1 °C e 0x0. Não há medição de corrente, tensão das células ou tensão mínima sob carga. A carga com rodas suspensas não equivale à deslocação no chão.

## 5. Testes unitários MotorController

Ruff: um erro corrigido, formatação realizada, All checks passed. Importação circular anterior corrigida. `unittest discover`: 14/14, 0,373 s, exit 0.

| Teste | Resultado |
|---|---|
| test_initialization | PASS |
| test_forward | PASS |
| test_backward | PASS |
| test_turn_left | PASS |
| test_turn_right | PASS |
| test_pwm_activation | PASS |
| test_stop | PASS |
| test_stop_after_interruption | PASS |
| test_invalid_speed | PASS |
| test_invalid_negative_speed | PASS |
| test_invalid_nan_speed | PASS |
| test_invalid_duration | PASS |
| test_zero_duration | PASS |
| test_closed_controller | PASS |

MagicMock, não hardware. 100% de sucesso dos testes não equivale a cobertura de código de 100%. Não foram validadas concorrência, ordem temporal completa dos sinais, falhas parciais ou cancelamento assíncrono.

## 6. Integração física MotorController

| Movimento | Pedido (ms) | Tempo método (ms) | Observação | Paragem | Alimentação antes/depois |
|---|---:|---:|---|---|---|
| STOP | — | 0,642 | Conforme esperado | Sim | 0x0/0x0 |
| FORWARD | 200 | 221,941 | Conforme esperado | Sim | 0x0/0x0 |
| BACKWARD | 200 | 221,871 | Conforme esperado | Sim | 0x0/0x0 |
| TURN_LEFT | 200 | 221,850 | Conforme esperado | Sim | 0x0/0x0 |
| TURN_RIGHT | 200 | 221,918 | Conforme esperado | Sim | 0x0/0x0 |

5/5 software PASS e observação física conforme; 30% e 100 Hz para movimentos. Média dos quatro métodos de movimento 221,895 ms; mínimo 221,850; máximo 221,941; amplitude 0,091 ms. Excesso médio sobre 200 ms: 21,895 ms, coerente com pausa nominal 20 ms mais overhead. Não é erro do período PWM nem garantia de reação do watchdog. STOP isolado não mede interrupção de movimento concorrente.

## 7. Índice de evidências

Diretoria `evidencias/logs/`, nomes observados no terminal/git status:
- V403_wifi_resilience.log; V403_battery_power_check.log; V403_idle_power_monitoring.log; V403_thermal_monitoring.log.
- V403_motor_stop_test.log; V403_gpio_post_stop.log.
- V403_motor_M1_test01.log a test04.log; V403_motor_M2_test01.log, M3 e M4 equivalentes; V403_motor_M1_reverse.log a M4_reverse.log.
- V403_combined_test01.log a test03.log; V403_post_combined_validation.log.
- V403_motor_controller_unit_tests.log; V403_controller_{stop,forward,backward,turn_left,turn_right}.log; V403_controller_post_validation.log.

Nem todos os ficheiros foram lidos integralmente; nomes e métricas suportados pelos excertos fornecidos. O conteúdo do log controller_post_validation não foi apresentado na consolidação grep. O cold boot não tem evidência confirmada. Não incluir logs privados sem revisão.

## 8. Aceitação e limitações

Aceite a camada de motores para utilização sequencial, supervisionada, em bancada. Não aceite ainda para autonomia sem supervisão. Sensor ultrassónico adiado (nível lógico ECHO não verificado); restantes sensores não testados. Watchdog real, cancelamento concorrente, rede sob atuação, proteção física independente, localização ArUco ID1, deslocação no chão, calibração e cooperação pendentes. 0x0 significa ausência de flags detetadas desde o arranque atual, não certificação da alimentação. V403 pode ser fechada como baseline de bancada com exclusões documentadas, após revisão e commit.
