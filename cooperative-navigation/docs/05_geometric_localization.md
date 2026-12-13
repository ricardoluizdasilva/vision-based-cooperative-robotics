# Localização geométrica

## Referencial

Origem: canto frontal esquerdo da arena.

Eixo X: positivo para a direita.

Eixo Y: positivo para o fundo da arena.

Unidade: centímetros.

## Limites físicos

- X: 0 a 100 cm.
- Y: 0 a 130 cm.

## Marcadores fixos

Os centros encontram-se fora da arena,
deslocados 7.5 cm ao longo das diagonais.

| ID | X cm | Y cm |
|---|---:|---:|
| 10 | -4.5728 | -5.9447 |
| 11 | 104.5728 | -5.9447 |
| 12 | 104.5728 | 135.9447 |
| 13 | -4.5728 | 135.9447 |

Dicionário: DICT_4X4_50.

A referência 12 foi excluída da homografia
operacional após inconsistências observadas.

## Transformação geométrica

1. Deteção dos cantos ArUco.
2. Correção da distorção da imagem.
3. Estimativa da homografia.
4. Projeção para o plano da arena.
5. Compensação da altura do marcador.

Modelo de compensação:

    P = C + (1 - h/H) * (Q - C)

C representa a projeção horizontal da câmara.

Q representa a interseção do raio visual
com o plano da arena.

h representa a altura do marcador.

H representa a altura vertical da câmara.

## Configuração principal

config/geometry_v405_100x130.json

## Validação

Quatro observações estáticas apresentaram
erros inferiores a 1 cm.

Este resultado não demonstra precisão
equivalente em toda a arena.

A posição horizontal da câmara utilizada
na compensação permanece aproximada.
