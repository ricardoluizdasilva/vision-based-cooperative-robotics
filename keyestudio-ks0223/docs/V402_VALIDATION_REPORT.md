# V402 — Relatório de validação experimental

> Revisão documental de 4/12/2026: secções originais descrevem a V402 histórica; consultar a adenda para o estado posterior V403.

Data: 1 de dezembro de 2026. Fonte: outputs de terminal fornecidos pelo utilizador nesta conversa. Resultados reportados, não repetidos pelo autor desta consolidação.

## 1. Infraestrutura

PI4 Rev 1.4, 8 GB, Debian 13.8, kernel final 6.18.65, Python 3.13.5. Temperaturas pontuais 47,2 e 57,9 °C; throttled=0x0. SSH ativo, zero serviços falhados. Python: 12 imports, relógio monotónico, PASS. GPIO: 12/12 operações digitais e 4/4 API PWM, PASS. GPIO13 permaneceu saída LOW após cleanup, recuperou input pull-down LOW após reboot. Sem medições físicas PWM. Ver GPIO_MAPPING.md.

## 2. EXP-01 e EXP-02 — Wi-Fi

Inicialmente PI5→PI4: 7/10 respostas, perda 30%, RTT médio 15,924 ms. Na baseline ampliada ambos os dispositivos tinham power save ON, BSSID distintos, mesmo canal 52. Na EXP-02 apenas PI4 foi alterado para OFF. RTT em ms.

| Experiência / direção | n | Intervalo | Perda | Média | Máximo | MDEV |
|---|---:|---|---:|---:|---:|---:|
| EXP01 PI4→router | 30 | 1 s | 0% | 5,995 | 11,182 | 1,875 |
| EXP01 PI5→router | 30 | 1 s | 0% | 18,039 | 83,616 | 19,665 |
| EXP01 PI4→PI5 | 30 | 1 s | 0% | 35,516 | 266,240 | 52,108 |
| EXP01 PI5→PI4 | 30 | 1 s | 3,33% | 35,713 | 390,104 | 70,037 |
| EXP02 PI4→router | 100 | 0,2 s | 0% | 5,956 | 16,164 | 1,924 |
| EXP02 PI4→PI5 | 100 | 0,2 s | 0% | 16,922 | 156,597 | 15,732 |
| EXP02 PI5→PI4 | 100 | 0,2 s | 0% | 18,008 | 129,906 | 14,317 |
| EXP02 PI4→PI5 | 30 | 1 s | 0% | 18,625 | 111,580 | 18,281 |
| EXP02 PI5→PI4 | 30 | 1 s | 0% | 16,918 | 88,057 | 13,429 |

360/360 respostas na EXP02 (incluindo router). Comparação a 1 s: RTT médio caiu 52,6% PI5→PI4 e 47,6% PI4→PI5. Melhoria observada, não causalidade comprovada: faltam repetições ON/OFF em condições equivalentes. Persistência de power save após reboot não comprovada inequivocamente.

## 3. EXP-03 — TCP e KRCP

Primeiro PING/PONG: ligação 120,311 ms, RTT aplicação 11,065 ms, total 131,376 ms. Sessão persistente: ligação 13,991 ms; PING 8,712 ms; STATUS 9,909 ms; HEARTBEAT 12,432 ms; INVALID 13,161 ms. Média 11,0535 ms. Quatro respostas esperadas, zero falhas. A sessão persistente evita repetir custo de estabelecimento, mas estas amostras não caracterizam toda a distribuição.

## 4. EXP-04 / EXP-05 — Desempenho

1000 HEARTBEAT numa sessão, intervalo nominal 200 ms, duração 199,944 s, ligação 13,300 ms. 1000/1000 ACK válidos, zero falhas, zero timeouts. O script marcou PASS pela entrega, não pelos objetivos temporais.

| Indicador | Resultado | Objetivo | Avaliação |
|---|---:|---:|---|
| Média | 21,190 ms | ≤30 ms | PASS |
| Mediana | 16,454 ms | ≤20 ms | PASS |
| P95 | 46,010 ms | ≤50 ms | PASS |
| P99 | 126,047 ms | ≤100 ms | Não atingido |
| Mínimo | 10,152 ms | — | observado |
| Máximo | 241,382 ms | — | observado |
| Desvio-padrão | 20,417 ms | — | observado |
| Ciclos excedidos | 3 | 0 | Não atingido |
| Timeouts | 0 | 0 | PASS |
| ACK válidos | 1000 | 1000 | PASS |
| Taxa de sucesso | 100% | 100% | PASS |

6/8 objetivos definidos atingidos. 982 respostas ≤100 ms, 15 entre >100 e ≤200 ms, 3 >200 ms. P95/P99 por nearest rank. Média acumulada aos 100/200/300/400/500/600/700/800/900/1000 pedidos: 18,212 / 18,402 / 21,955 / 21,657 / 21,582 / 20,946 / 20,900 / 20,827 / 21,015 / 21,190 ms. Não existem amostras individuais do RTT neste output. Não é possível localizar os picos ou medir jitter temporal de envio com precisão. Teste sequencial, sem carga de visão ou movimento representativa demonstrada. RTT não equivale a atraso unidirecional.

## 5. EXP-06 a EXP-08 — Tolerância a falhas

8/8 PASS: JSON malformado; versão inválida; robot_id inválido; MOVE rejeitado; recuperação na mesma sessão; nova ligação após encerramento do cliente; timeout de inatividade (servidor 10 s); reconexão após timeout. T06 não simula corte físico Wi-Fi e T08 não implementa reconexão automática.

## 6. EXP-09 — Watchdog

15/15 PASS, execução 0,002 s, exit 0, Ruff All checks passed. Testes: estado inicial; MOVE sem ARM; ARM sem heartbeat; MOVE válido; temporizador MOVE; durações inválidas; heartbeat não estende MOVE; timeout em READY; timeout em MOVING; STOP; desconexão; não reinício automático; recuperação explícita; heartbeat tardio; bloqueio de substituição de movimento ativo. O tempo de execução dos testes não é tempo de reação do watchdog. FakeClock e tick explícito validam lógica, não concorrência ou comportamento físico.

## 7. Conclusão e pendências

Nove experiências realizadas; desempenho temporal com aceitação parcial. Infraestrutura apta a prosseguir para inspeção elétrica e integração física, não para operação autónoma segura. Pendente: confirmar persistência do Wi-Fi e reserva DHCP, integrar supervisor real e testar sob carga e perda física de rede, verificar pinagem/revisão/ alimentação/STBY/níveis lógicos, medir PWM, testar motores e sensores, calibração e cooperação. Confirmar commit, push e tag V402. Não foram alterados código V308 ou configuração PI5 nos procedimentos relatados.

## 8. Adenda — consolidação em 4 de dezembro de 2026

A persistência do power save OFF foi posteriormente demonstrada num reinício por software V403, após recriação do perfil Wi-Fi. A reserva DHCP e o cold boot continuam por confirmar. A tag V402 foi publicada apontando para `6ed2272`; a documentação não estava nessa tag e é acrescentada retrospetivamente. As métricas V402 mantêm-se históricas: não inferir que os objetivos P99 e ciclos excedidos passaram devido à recuperação da rede. Não houve nova experiência de 1000 heartbeats com motores ativos. Consultar V403_VALIDATION_REPORT.md para os testes físicos posteriores.

