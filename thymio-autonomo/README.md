# Thymio Autonomous Navigation

## Objetivo

Projeto académico de navegação autónoma
utilizando o robô Thymio II Wireless,
visão computacional externa e planeamento.

## Baseline

V308 - 2026-11-30.

A demonstração física realizada consistiu
na aproximação à lata de Coca-Cola e,
posteriormente, à chávena.

## Tecnologias

- Raspberry Pi 5.
- Câmara Sony IMX500.
- OpenCV e ArUco.
- YOLOv8n.
- Planeamento A*.
- Comunicação Thymio Wireless.
- Firmware Aseba.
- Python e Conda.

## Organização

    config/       Configurações
    src/          Código e firmware
    evidencias/   Resultados experimentais
    recursos/     Marcadores
    modelos/      Pesos locais
    backups/      Versões históricas
    docs/         Documentação técnica

## Armazenamento

As fotografias experimentais utilizam Git LFS.

Os pesos YOLO são preservados separadamente.

Os arquivos ZIP históricos são parciais e não
substituem a baseline completa.

## Evolução

Este projeto constitui a baseline de referência
para o sistema de navegação cooperativa:

https://github.com/ricardoluizdasilva/cooperative-navigation

## Segurança

Os programas de navegação física devem ser
utilizados apenas em condições supervisionadas.

A configuração V308 não deve ser aplicada
diretamente à arena V406.5 sem adaptação.
