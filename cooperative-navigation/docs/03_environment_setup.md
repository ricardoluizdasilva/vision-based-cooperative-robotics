# Ambientes de desenvolvimento

## Sistema operativo

Debian GNU/Linux 13.7, arquitetura aarch64.

## Python do sistema

- Python 3.13.5.
- OpenCV 4.10.0.
- NumPy 2.2.4.
- Picamera2 e libcamera.

Utilizado para aquisição contínua de imagens.

## Conda thymio

- Python 3.10.22.
- OpenCV 5.0.0.
- NumPy 2.2.6.
- SciPy 1.15.2.
- Pandas 2.3.3.

Utilizado para geometria e planeamento.

## Conda thymio-yolo

- Python 3.11.18.
- OpenCV 5.1.0.
- PyTorch 2.15.0.
- Ultralytics 8.4.223.

Inferência YOLO executada no CPU.

## Inventários

Consultar docs/environment/ para:

- Exportações YAML.
- Listagens explícitas Conda.
- Dependências pip.
- Inventário de pacotes Debian.
- Caracterização do Raspberry Pi 5.

## Reprodução

As exportações documentam o ambiente observado.

A reconstrução integral num ambiente novo
ainda não foi validada.

Os pacotes instalados através de pip exigem
particular atenção durante a reconstrução.

Não alterar os ambientes funcionais durante
a consolidação da baseline.
