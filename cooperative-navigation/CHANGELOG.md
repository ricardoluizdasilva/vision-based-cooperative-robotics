# Changelog


## V407.1 - 2026-12-06

- Implement central safety supervisor.
- Implement safety state machine.
- Validate perception freshness and motion geometry.
- Integrate live perception in dry-run mode.
- Define common robot executor contract.
- Implement simulated Thymio and Keyestudio executors.
- Implement sequential execution coordinator.
- Complete 69 automated regression tests.
- Preserve successful and unsuccessful experiments.
- Physical motion remains disabled.


## V406.5 - 2026-12-06

- Geração automática de pontos de aproximação.
- Associação dos objetos-alvo aos robôs.
- Avaliação de 36 candidatos por objeto.
- Seleção da trajetória válida de menor comprimento.
- Planeamento sequencial da missão.
- EXP23 concluída com PASS para ambos os robôs.

## V406.4 - 2026-12-06

- Integração do YOLOv8n.
- Localização métrica dos objetos.
- EXP22: nenhuma deteção a 1280 pixels.
- EXP22B: quatro deteções a 2048 pixels.
- Confirmação visual de dois objetos-alvo.
- Identificação de um falso positivo e uma duplicação.

## V406.3 - 2026-12-05

- Integração da localização contínua com o A*.
- Validação da atualidade do estado publicado.
- Exportação de planos de missão em JSON.
- EXP21 concluída com PASS em duas execuções.

## V406.2 - 2026-12-05

- Inclusão de obstáculos no planeador.
- Verificação de segmentos livres.
- Rejeição de objetivos inseguros.
- EXP20A, EXP20B e EXP20C concluídas com PASS.

## V406.1 - 2026-12-05

- Implementação modular do algoritmo A*.
- Grelha de ocupação com células de 5 cm.
- Vizinhança de oito direções.
- Simplificação de trajetórias.
- EXP19 concluída com PASS.

## V405.8 - 2026-12-05

- Modelo angular inicial dos dois robôs.
- Compensação dos desvios angulares dos marcadores.
- Orientação cinemática ainda provisória.

## V405.7.1 - 2026-12-05

- Homografia estabilizada durante a sessão.
- Inicialização com múltiplas observações.
- Monitorização das referências fixas.
- Invalidação da localização em caso de perda
  das referências necessárias.

## V405.7 - 2026-12-05

- Aquisição contínua com Picamera2.
- Localização simultânea dos dois robôs.
- Publicação atómica do estado em JSON.
- Registo experimental em JSONL.

## V405.5 - 2026-12-05

- Localização geométrica com homografia.
- Compensação da altura dos marcadores.
- Validação estática em quatro posições observadas.
- Seleção do modelo intrínseco D_standard.

## V405 - 2026-12-05

- Configuração do coordenador central.
- Preparação da arena experimental.
- Deteção ArUco dos robôs e referências fixas.
- Calibração intrínseca e extrínseca da câmara.
- Investigação e correção da geometria da arena.
