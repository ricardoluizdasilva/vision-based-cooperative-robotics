# V403 — Integração do hardware Keyestudio KS0223

**Projeto:** Robótica e Visão — Mestrado em Inteligência Artificial  
**Atualização:** 4 de dezembro de 2026  
**Estado:** controlo dos motores validado em bancada; encerramento documental e integração de segurança pendentes.

## 1. Objetivo e fronteiras

Integrar o segundo robô obrigatório na arquitetura cooperativa: PI5 com IMX500, OpenCV, ArUco, YOLOv8n e planeamento A*; Thymio 2 Wireless ID 0 (V308); Keyestudio KS0223 com PI4 e futuro ArUco ID 1. Objetivo: alcançar objetos-alvo sem recolha. Arena de referência 50 × 60 cm; calibração anterior do centro com erro 0,736 cm não valida a localização do Keyestudio. Nesta versão não há navegação no chão, localização ID 1 validada ou cooperação física.

## 2. Inventário e montagem

PI4 Model B Rev 1.4, 8 GB, microSD 32 GB, Debian 13.8 ARM64, Python 3.13.5, venv com system-site-packages, rpi-lgpio. Shield KS0223, quatro motores DC, ventoinha, baterias Samsung INR18650-30Q novas reportadas (3,6 V nominal, 3000 mAh por célula), carregador XTAR VC2SL. Topologia efetiva, proteção das células e estado de carga não foram medidos/confirmados. Não assumir existência de BMS. Confirmar especificações, polaridade, proteção e tensão sob carga antes de operação prolongada. Não combinar USB-C e alimentação da expansão sem verificar isolamento.

A montagem teve dois incidentes iniciais: M2 acionado involuntariamente, corrigido após reencaixe da placa; ventoinha bloqueada por plástico, removido com pinça. Ver registo de incidentes. Posteriormente Wi-Fi recuperado e reinício validado. Rodas suspensas em suporte estável para todos os testes de atuação; interruptor acessível, operador presente. Cortar alimentação em comportamento inesperado.

## 3. Configuração e camadas

| Camada | Estado |
|---|---|
| PI5 / V308 | Preservados nos procedimentos relatados |
| KRCP v1.0 | Diagnóstico V402, MOVE rejeitado |
| Executor/watchdog | Simulação V402, integração V404 pendente |
| MotorController | Lógica e bancada validadas |
| rpi-lgpio / GPIO | API e atuação dos quatro motores validadas |
| Sensores locais | Pinagem documental; não ativados nesta validação |

Ficheiro `config/gpio.yaml`: BCM, 100 Hz, M1/M2 esquerda e M3/M4 direita, M2/M4 invertidos. Limites bancada 30% e 1000 ms, segurança proposta heartbeat 200 ms, timeout 500 ms, movimento 200 ms. Ver GPIO_MAPPING.md. O controlador atual também fixa limites no código; evitar divergências entre YAML e implementação.

## 4. Implementação incremental

| Etapa | Script / evidência | Resultado |
|---|---|---|
| V403.1 | diagnóstico GPIO, Wi-Fi e alimentação | reinício validado, cold boot pendente |
| V403.2 | scripts/test_motor_stop.py | 12 LOW, 10 s, sem movimento observado |
| V403.3–6 | scripts/test_motor_individual.py | quatro motores, 30%, 1000 ms, rotação regular |
| V403.7 | testes reverse | quatro sentidos inversos e posições confirmados |
| V403.8 | scripts/test_motor_combined.py | 200/500/1000 ms, software PASS, marcha frente observada |
| V403.9 | src/hardware/motors.py | 14/14 unitários, 5/5 físicos |
| V403.10 | pesquisa documentação sensores | pinagem identificada; teste adiado |
| V403.11 | documentação e Git | documentação preparada; commit/tag por executar |

## 5. MotorController

`initialize()` configura primeiro PWM LOW, depois direção LOW, cria quatro canais a 0%. `move(left,right,duration_ms)` valida valores finitos, rejeita booleanos e limites inválidos, solicita stop, aguarda 20 ms, normaliza direções, aplica PWM, aguarda deadline monotónico e solicita stop em finally. `close()` tenta parar PWM e verifica níveis LOW. `faulted` bloqueia novas atuações após determinadas falhas; context manager inicializa e encerra. Injeção GPIO permite testes MagicMock.

| Movimento | Esquerda M1/M2 | Direita M3/M4 |
|---|---:|---:|
| forward | +30 | +30 |
| backward | -30 | -30 |
| turn_left | -30 | +30 |
| turn_right | +30 | -30 |
| stop | 0 | 0 |

Valores são duty cycle lógico, não velocidades calibradas. A rotação diferencial foi verificada pelas rodas suspensas, não pela trajetória no chão. O método é bloqueante, não thread-safe e não garante paragem em SIGKILL, falha de hardware ou OS. A ausência de cleanup global evita alterar outros pinos mas não garante estado após saída. A pausa de 20 ms é uma opção de desenho, não requisito elétrico medido.

## 6. Reprodução dos testes

Na raiz do projeto, `.venv` ativa:
```bash
ruff check src/ tests/ scripts/
python -m unittest discover -s tests -p test_motor_controller.py -v
```

Os testes unitários substituem GPIO por MagicMock. Antes de qualquer atuação física confirmar carga, rodas suspensas, ausência de outros controladores, interruptor acessível, USB-C desligada, ventoinha e `vcgencmd get_throttled` igual a 0x0. Executar um movimento de cada vez, confirmar paragem e ausência de avisos antes do seguinte. Não executar em chão ou sem operador. Exemplo de teste já realizado:
```bash
python -m scripts.test_motor_controller --movement forward --speed 30 --duration 200
```

Comandos aceites: stop, forward, backward, turn_left, turn_right. O stop inicial não ativa intencionalmente motores. Usar `python -m` para resolver o pacote src. Após o teste, `pinctrl get 0-27`, `vcgencmd get_throttled`, `vcgencmd measure_temp`. Ver relatório experimental para números e limitações. Nunca repetir `test_gpio_functional.py` V402 com a expansão montada.

## 7. Sensores e decisão de âmbito

TRIG GPIO14, ECHO GPIO4; servos GPIO5/7/6. A documentação original usa espera ilimitada de ECHO e `time.time()`. Proposta futura: timeout 30 ms, trigger >=10 µs, monotónico, intervalo 100 ms, mediana cinco leituras, estado inválido em timeout. Medição a 5/10/15/20/30/50 cm e sem alvo. Não implementar/ativar fisicamente enquanto não confirmar nível ECHO compatível com 3,3 V. O sensor é complementar; adiado para não bloquear o projeto. Não apresentar como mecanismo de segurança já funcional.

## 8. Transição V404 e próximos milestones

V404: rever concorrência/cancelamento do MotorController, implementar executor e watchdog real, validar perdas de comunicação e integração KRCP em bancada. V405: ArUco ID 1, calibração geométrica e movimentos no chão sob supervisão após validações de segurança; V406: navegação autónoma; V407: cooperação; V408: validação, demonstração e relatório. Prazo reportado: 14/12/2026. A ordem é uma proposta, não cronograma concluído. A alimentação sob carga real, proteção elétrica, cold boot e corte independente continuam pendentes.

## 9. Estrutura e versionamento

`config/gpio.yaml`, `src/__init__.py`, `src/hardware/__init__.py`, `src/hardware/motors.py`, `scripts/test_motor_{stop,individual,combined,controller}.py`, `tests/test_motor_controller.py`, `evidencias/logs/`, `docs/`. O ficheiro acidental motors.pyes foi eliminado. Branch feature/v403-hardware-integration; V402 publicada em 6ed2272. A tag V403 ainda não existe. Rever logs por dados privados antes de staging; não incluir credenciais, backups NetworkManager, chaves ou .venv. Esta documentação não contém cópia do código executado nem dos logs originais; é consolidação dos resultados fornecidos.
