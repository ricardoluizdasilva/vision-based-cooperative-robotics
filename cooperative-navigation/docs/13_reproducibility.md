# Reprodução das experiências

## Pré-requisitos

Consultar a documentação dos ambientes,
a configuração física e as calibrações.

Executar a partir da raiz do projeto.

## Verificação da integridade

```bash
sha256sum -c docs/manifests/V406.5_SHA256SUMS
```

O manifesto integral inclui pesos preservados
fora do Git. Estes devem ser recuperados antes
da verificação completa.

## EXP19 - Planeamento simulado

```bash
conda activate thymio
python scripts/simular_planeamento_v406.py
```

## EXP20 - Obstáculos

```bash
conda activate thymio
python scripts/testar_planeamento_v406.py
```

## EXP21 - Perceção contínua

Terminal 1:

```bash
/usr/bin/python3 -u scripts/localizacao_cinematica_v405.py --frames 2000
```

Terminal 2:

```bash
conda activate thymio
python scripts/planear_missao_v406.py --thymio-goal 75 35 --keyestudio-goal 35 105
```

## EXP22B - Deteção YOLO

Utiliza a fotografia original e os dados
geométricos preservados da EXP22.

```bash
conda activate thymio-yolo
python scripts/localizar_objetos_v406.py --imgsz 2048 --confidence 0.15
```

## EXP23 - Aproximação aos objetos

Utiliza os resultados visualmente validados
da EXP22B e a configuração dos objetos.

```bash
conda activate thymio
python scripts/planear_aproximacao_v406.py
```

## Preservação dos resultados

Alguns programas escrevem para caminhos de
evidências fixos.

Executar novas experiências numa cópia de
trabalho ou preservar previamente os resultados.

## Segurança

Nenhum destes procedimentos autoriza movimentos
físicos dos robôs.
