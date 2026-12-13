"""Mapa discreto de arena; coordenadas em centímetros, origem frontal esquerda."""
from dataclasses import dataclass
from math import hypot

@dataclass(frozen=True)
class MapaArena:
    largura_cm: float = 50.0
    profundidade_cm: float = 60.0
    celula_cm: float = 5.0
    margem_cm: float = 10.0
    obstaculos: tuple = ()  # (x_cm, y_cm, raio_cm), círculo de exclusão
    folga_obstaculos_cm: float = 3.0

    def __post_init__(self):
        if self.celula_cm <= 0 or self.margem_cm < 0 or self.folga_obstaculos_cm < 0:
            raise ValueError('Dimensões e margens inválidas')
        if abs(self.largura_cm / self.celula_cm - round(self.largura_cm / self.celula_cm)) > 1e-9 or abs(self.profundidade_cm / self.celula_cm - round(self.profundidade_cm / self.celula_cm)) > 1e-9:
            raise ValueError('A arena deve ser múltipla da dimensão da célula')

    @property
    def colunas(self): return round(self.largura_cm / self.celula_cm)

    @property
    def linhas(self): return round(self.profundidade_cm / self.celula_cm)

    def celula(self, x_cm, y_cm):
        if not (0 <= x_cm < self.largura_cm and 0 <= y_cm < self.profundidade_cm):
            raise ValueError('Coordenadas fora da arena')
        return (int(x_cm // self.celula_cm), int(y_cm // self.celula_cm))

    def centro(self, celula):
        c, l = celula
        return ((c + .5) * self.celula_cm, (l + .5) * self.celula_cm)

    def livre(self, celula):
        c, l = celula
        if not (0 <= c < self.colunas and 0 <= l < self.linhas): return False
        x, y = self.centro(celula)
        if not (self.margem_cm <= x <= self.largura_cm-self.margem_cm and self.margem_cm <= y <= self.profundidade_cm-self.margem_cm): return False
        return all(hypot(x-ox, y-oy) > raio+self.folga_obstaculos_cm for ox,oy,raio in self.obstaculos)

    def vizinhos(self, celula):
        c, l = celula
        for vizinho in ((c+1,l),(c-1,l),(c,l+1),(c,l-1)):
            if self.livre(vizinho): yield vizinho
