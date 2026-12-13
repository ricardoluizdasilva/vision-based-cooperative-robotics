# V402 — KRCP v1.0 e supervisão local

> Revisão documental de 4/12/2026: secções originais descrevem a V402 histórica; consultar a adenda para o estado posterior V403.

## Transporte

TCP IPv4, porta 8765, sessão persistente, UTF-8 NDJSON (um objeto JSON por linha terminada em LF). Limite do servidor diagnóstico: 4096 bytes incluindo LF. PI5 cliente 192.168.1.129; PI4 servidor 192.168.1.184. Endereços DHCP, sujeitos a alteração. O servidor restringe o cliente pelo IP, não autentica criptograficamente. TCP_NODELAY foi utilizado. Timeout de inatividade do servidor: 10 s; timeout do cliente de desempenho: 2 s por operação; ligação inicial: 5 s.

## Mensagens

Pedido:
```json
{"protocol_version":1,"command_id":"cmd-0001","robot_id":"keyestudio","command":"PING","payload":{}}
```
Resposta:
```json
{"protocol_version":1,"command_id":"cmd-0001","robot_id":"keyestudio","status":"ACK","payload":{"response":"PONG"}}
```

| Comando | Resposta implementada |
|---|---|
| PING | ACK, response=PONG |
| STATUS | ACK, state=DIAGNOSTIC, motors_enabled=false, uptime_seconds |
| HEARTBEAT | ACK, response=ALIVE |
| MOVE / desconhecido | ERROR, Unsupported command |

JSON malformado, versão e robot_id incorretos foram rejeitados. O servidor valida command_id não vazio, versão, robot_id e comando. Não é um validador completo de esquema: tipos estritos da versão, conteúdo de payload, unicidade de IDs, autenticação, proteção contra replay e limites de tempo absolutos de framing ainda não estão implementados. Uma linha demasiado grande ou incompleta causa encerramento no código apresentado. ACK de diagnóstico não prova execução física.

## Execução

No PI4, sem periféricos:
```bash
cd ~/projetos/robotica/keyestudio
source .venv/bin/activate
python scripts/test_tcp_server.py
```
No PI5, cliente temporário sem criar ficheiros:
```bash
python3 - <<'PY'
import json, socket
with socket.create_connection(('192.168.1.184',8765),timeout=5) as s:
    s.settimeout(2)
    with s.makefile('rb') as stream:
        for i, cmd in enumerate(('PING','STATUS','HEARTBEAT')):
            request = dict(protocol_version=1,command_id=f'diag-{i}',robot_id='keyestudio',command=cmd,payload={})
            s.sendall((json.dumps(request)+'\n').encode())
            raw = stream.readline(4097)
            if not raw or len(raw)>4096 or not raw.endswith(b'\n'):
                raise RuntimeError('Invalid framing')
            response=json.loads(raw)
            assert response['status']=='ACK' and response['command_id']==request['command_id']
            print(response)
PY
```
Este bloco é um exemplo de reprodução simplificado, não o cliente original de desempenho. Encerrar servidor diagnóstico com Ctrl+C quando não estiver em uso. Não expor a porta à Internet.

## Executor e watchdog simulados

Parâmetros propostos: heartbeat 200 ms; timeout watchdog 500 ms; MOVE máximo 200 ms; supervisão futura nominal 10 ms. Nenhum destes tempos é um limite de segurança física validado.

| Estado | Transições |
|---|---|
| DISARMED | ARM explícito com heartbeat recente → READY |
| READY | MOVE válido → MOVING; timeout/desconexão → FAULT |
| MOVING | STOP/fim da duração → READY; timeout/desconexão → FAULT |
| FAULT | RESET explícito → DISARMED; heartbeat não rearma |

Heartbeat não estende MOVE; movimento ativo não pode ser substituído. Durações não finitas, booleanas, nulas ou fora do intervalo são rejeitadas. O relógio monotónico evita efeitos de ajustes NTP. O simulador chama tick explicitamente; não existe thread de supervisão real. Foram validadas 15 regras com FakeClock.

Na integração futura: supervisor independente da receção TCP, sincronização de estado, prioridade STOP, rejeição de comandos antigos/duplicados, ausência de repetição automática de MOVE, reconexão em estado desarmado, validação elétrica de paragem e proteção contra falha do processo. A tolerância à falha física de rede e a latência real de atuação ainda não foram medidas.

## Adenda V403 — contrato para integração V404

Em 4/12/2026, MotorController validado em bancada (14 testes unitários, cinco movimentos físicos). O servidor KRCP continua diagnóstico e rejeita MOVE; não houve integração física remota. Não tratar os comandos seguintes como API de rede já disponível.

Interface local: `move(left,right,duration_ms=200)`, `forward`, `backward`, `turn_left`, `turn_right`, `stop`, `initialize`, `close`. Duty lógico de -30 a +30; duração inteira 1–200 ms. Métodos direcionais recebem magnitude não negativa. A configuração YAML fixa BCM e 100 Hz. Os métodos de movimento são bloqueantes e incluem pausa de 20 ms antes de ativação. Tempo observado do método ~221,85–221,94 ms para 200 ms solicitados; STOP isolado 0,642 ms, não latência de emergência concorrente. O controlador atual não é thread-safe.

### Requisitos de desenho V404 (proposta)

- Separar receção TCP, supervisão e atuação; proprietário único do GPIO, cancelamento cooperativo e sincronização de estado. STOP/desconexão/timeout têm prioridade, sem possibilidade de reativação por comando em curso ou fila antiga.
- Distinguir prazo do heartbeat, prazo de acionamento e tempo total do método. Medir deadline e atraso de paragem com relógio monotónico. Heartbeat não prolonga movimento. Não presumir que 10 ms de supervisão garantem reação nesse prazo.
- Validar esquema, IDs, limites, estado ARM/RESET e comandos duplicados; definir ACK de aceitação versus conclusão. Reconexão sem retomar movimentos. Nenhum comando de movimento deve ser aceite pelo servidor atual.
- Testar cancelamento durante pausa de direção, ativação, espera e paragem; falha parcial de GPIO, exceções, concorrência, perda Wi-Fi e processo terminado. Validar em simulação antes de bancada. Proteção física independente necessária para falhas que Python não pode tratar.
- Não utilizar sensor ultrassónico como condição de segurança validada: proteção ECHO e implementação pendentes. Se futuramente integrado, falhas/leituras antigas devem ter política explícita e não bloquear supervisão.

Parâmetros V402 permanecem propostas (heartbeat 200 ms, watchdog 500 ms, supervisão 10 ms, movimento nominal 200 ms, duty máximo inicial 30%). A tolerância de latência precisa de ser reavaliada sob carga real e com os dois robôs. Não alterar V308/PI5 nesta fase de desenvolvimento local.

