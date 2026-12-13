# Missão cooperativa

## Objetivo

Aproximação autónoma dos dois robôs
aos respetivos objetos, sem recolha.

## Atribuição

- Thymio ID 0: lata de Coca-Cola.
- Keyestudio ID 1: chávena.

A atribuição é definida por configuração.

Não existe ainda um algoritmo de atribuição
dinâmica de tarefas.

## Planeamento

São gerados 36 pontos de aproximação
por objeto, com intervalos de 10 graus.

O planeador rejeita posições incompatíveis
com os limites ou os obstáculos.

A trajetória válida de menor comprimento
é selecionada entre os candidatos avaliados.

## EXP23

| Indicador | Thymio | Keyestudio |
|---|---:|---:|
| Candidatos validos | 17 | 15 |
| Objetivo X cm | 82.287 | 35.516 |
| Objetivo Y cm | 75.891 | 64.565 |
| Orientacao final graus | 60 | 250 |
| Trajetoria cm | 24.075 | 14.838 |

## Coordenação sequencial

1. Planeamento do Thymio.
2. Simulação da chegada ao objetivo.
3. Planeamento do Keyestudio.

Na execução futura, o segundo robô só deverá
avançar após confirmação da paragem do primeiro.

Será necessário replanear com as posições reais.

## Estado

PASS_PLANNING.

NAVIGATION AUTHORIZED: FALSE.
