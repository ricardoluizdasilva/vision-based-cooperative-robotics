# Reprodutibilidade

## Recuperação

```bash
git clone git@github.com:ricardoluizdasilva/thymio-autonomo.git
cd thymio-autonomo
git checkout V308
git lfs pull
```

## Integridade

```bash
sha256sum -c docs/manifests/V308_GIT_SHA256SUMS
git lfs fsck
```

## Dependências

Consultar:

- config/ambientes/thymio_environment.yml
- docs/environment/
- docs/models/

Os pesos YOLO deverão ser recuperados
separadamente e verificados pelo manifesto.

## Execução

Os comandos históricos e parâmetros físicos
deverão ser confirmados no código e nos
resultados das sessões experimentais.

Não executar programas de movimento apenas
para verificar a recuperação do repositório.

## Limitações

A recuperação dos ficheiros não demonstra,
por si só, a reconstrução funcional integral
do ambiente histórico.
