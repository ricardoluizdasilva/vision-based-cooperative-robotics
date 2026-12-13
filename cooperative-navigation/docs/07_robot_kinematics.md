# Modelo cinemático dos robôs

## Referencial angular

- 0 graus: direita.
- 90 graus: fundo da arena.
- 180 graus: esquerda.
- 270 graus: frente da arena.

## Orientação inicial

| Robo | Offset angular provisório |
|---|---:|
| Thymio | 94.6676 graus |
| Keyestudio | -0.6115 graus |

Os valores foram estimados com os robôs
orientados fisicamente para 270 graus.

A validação em diferentes orientações
permanece pendente.

## Centros cinemáticos

O sistema utiliza atualmente o centro
do marcador como referência de posição.

Os desfasamentos longitudinais e laterais
ainda não foram medidos.

## Raio circunscrito

    r = sqrt(largura² + comprimento²) / 2

Margem experimental adicional: 3 cm.

| Robo | Raio com margem |
|---|---:|
| Thymio | 10.7078 cm |
| Keyestudio | 17.2149 cm |

## Configuração

config/robots/kinematics_v405.json

## Limitações

A reconstrução métrica do marcador Keyestudio
apresentou discrepâncias dimensionais.

Os valores atuais não autorizam a execução
física de trajetórias.
