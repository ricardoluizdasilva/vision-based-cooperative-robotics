# Planeamento de trajetórias A*

## Implementação

src/planning/astar.py

## Mapa de ocupação

Arena: 100 x 130 cm.

Células: 5 cm.

Grelha: 20 x 26, total de 520 células.

## Estratégia

- Vizinhança de oito direções.
- Heurística octile.
- Prevenção de cortes diagonais de obstáculos.
- Verificação geométrica de segmentos.
- Simplificação das trajetórias.
- Inclusão dos limites da arena.
- Representação circular dos obstáculos.

## Funções principais

- OccupancyGrid.
- astar.
- simplify_path.
- distance_to_segment.

## Validação

EXP19: planeamento cooperativo em simulação.

EXP20A: desvio de obstáculo.

EXP20B: prevenção de colisão entre robôs.

EXP20C: rejeição de objetivo inseguro.

EXP21: planeamento a partir da perceção real.

EXP23: planeamento automático de aproximação.

## Configuração

config/planning/planner_v406.json

## Limitações

A ausência de colisões foi avaliada no modelo.

Os obstáculos são considerados estacionários.

As margens e os raios ainda exigem validação
física antes da autorização dos movimentos.
