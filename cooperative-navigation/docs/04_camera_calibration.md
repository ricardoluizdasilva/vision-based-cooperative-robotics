# Calibração da câmara

## Configuração

Resolução: 4056 x 3040.

Câmara inclinada relativamente à arena.

Altura vertical física: 105 cm.

## Calibração intrínseca

Tabuleiro de calibração:

- 9 x 6 cantos internos.
- Quadrados de 2 cm.

Foram avaliados quatro modelos de distorção:

- A_radial_k1.
- B_radial_k1_k2.
- C_radial_k1_k2_k3.
- D_standard.

Foram utilizadas 26 imagens de treino e quatro
imagens de validação para seleção do modelo.

Modelo selecionado: D_standard.

RMSE de treino: 1.4813 px.

Erro de validação: 3.9872 px.

## Calibração extrínseca

Foram investigados métodos baseados em:

- Centros dos marcadores fixos.
- IPPE e refinamento numérico.
- Correspondências de 16 cantos.

O modelo D_standard de 16 pontos estimou
uma altura de aproximadamente 96.0038 cm.

A altura física medida é 105 cm.

RMSE de reprojeção: aproximadamente 25.99 px.

Estas discrepâncias impediram considerar
a pose extrínseca integralmente validada.

## Estratégia operacional

Homografia do plano da arena combinada com
compensação da altura dos marcadores.

## Evidências

- calibration/intrinsics/
- calibration/extrinsics/
- calibration/extrinsics_16points/
- evidencias/calibracao_intrinseca/
- evidencias/calibracao_extrinseca/

Os resultados anteriores à correção geométrica
são mantidos para rastreabilidade experimental.
