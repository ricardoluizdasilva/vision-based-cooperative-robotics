
## Encerramento definitivo da validacao V404

Data: 05/12/2026

### EXP-PHY-REMOTE-09 - Heartbeat timeout

A primeira tentativa foi interrompida durante a
preparacao do executor devido a uma condicao de
recuperacao de falha nao satisfeita.

A segunda tentativa, realizada numa nova instancia
do servidor fisico, terminou com sucesso.

Resultados:

- Verificacoes: 30/30.
- Falhas: 0.
- Timeout do heartbeat detetado.
- Motivo WATCHDOG_TIMEOUT confirmado.
- Comando MOVE rejeitado apos timeout.
- Rearme automatico impedido.
- PowerMonitor operacional.
- Alimentacao normal.
- Paragem fisica confirmada visualmente.

Resultado: FUNCTIONAL PASS.

### Consolidacao final

- Testes automatizados: 200/200.
- Experiencias fisicas remotas: 10/10 concluidas.
- Movimentos fundamentais: 4/4 validados.
- Verificacoes nas execucoes bem-sucedidas: 298/298.
- Cancelamento antecipado por STOP: 24/24.
- Cancelamento por desconexao: 33/33.
- Heartbeat timeout: 30/30.
- Cancelamento interno STOP para PWM zero: 0.673954 ms.
- Cancelamento interno desconexao para PWM zero:
  0.551566 ms.
- Ciclos acumulados de supervisao nas duas sessoes
  fisicas documentadas: 296303.
- Leituras acumuladas do PowerMonitor: 15163.
- Encerramento controlado do servidor validado.

As tentativas falhadas permanecem preservadas
nas evidencias experimentais.

Estado da V404:
Validacao tecnica de bancada concluida.

As latencias registadas representam operacoes
de software sobre GPIO, nao medicoes eletricas
ou mecanicas independentes.
