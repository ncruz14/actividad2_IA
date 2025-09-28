"""
Sistema inteligente basado en reglas para calcular la mejor ruta
entre dos puntos en un sistema de transporte masivo local.
"""

from __future__ import annotations
from dataclasses import dataclass
from collections import defaultdict, deque
import heapq
from typing import Dict, List, Tuple, Set, Optional, Iterable

# ==========================
# Base de Conocimiento (BK)
# ==========================

@dataclass(frozen=True)
class Conexion:
    u: str
    v: str
    linea: str
    minutos: float

class BaseConocimiento:
    def __init__(self):
        self.estaciones: Set[str] = set()
        self.estacion_lineas: Dict[str, Set[str]] = defaultdict(set)
        self.conexiones: List[Conexion] = []
        self._adj: Dict[str, List[Conexion]] = defaultdict(list)

    def agregar_estacion(self, nombre: str, lineas: Iterable[str]):
        self.estaciones.add(nombre)
        for l in lineas:
            self.estacion_lineas[nombre].add(str(l))

    def agregar_conexion(self, u: str, v: str, linea: str, minutos: float, bidireccional: bool = True):
        c1 = Conexion(u, v, linea, float(minutos))
        self.conexiones.append(c1)
        self._adj[u].append(c1)
        if bidireccional:
            c2 = Conexion(v, u, linea, float(minutos))
            self.conexiones.append(c2)
            self._adj[v].append(c2)

    def pertenece_a_linea(self, estacion: str, linea: str) -> bool:
        return linea in self.estacion_lineas.get(estacion, set())

    def adyacentes(self, estacion: str) -> List[Conexion]:
        return list(self._adj.get(estacion, []))

    def es_transbordo(self, estacion_prev: Optional[str], linea_prev: Optional[str], estacion_actual: str, linea_actual: str) -> bool:
        if estacion_prev is None or linea_prev is None:
            return False
        if linea_prev == linea_actual:
            return False
        return self.pertenece_a_linea(estacion_actual, linea_prev) and self.pertenece_a_linea(estacion_actual, linea_actual)

# =======================
# Modelo de costo / reglas
# =======================

@dataclass
class ParametrosCosto:
    penalizacion_transbordo: float = 4.0

@dataclass
class Paso:
    desde: str
    hasta: str
    linea: str
    minutos: float
    transbordo: bool

@dataclass
class PlanRuta:
    origen: str
    destino: str
    pasos: List[Paso]
    total_minutos: float
    total_transbordos: int

    def imprimir(self):
        print(f"Ruta {self.origen} -> {self.destino}")
        print(f"Tiempo total: {self.total_minutos:.1f} min | Transbordos: {self.total_transbordos}")
        for i, p in enumerate(self.pasos, 1):
            tflag = " (transbordo)" if p.transbordo else ""
            print(f"{i:02d}. {p.desde} -> {p.hasta} por {p.linea}: {p.minutos:.1f} min{tflag}")

def costo_tramo(con: Conexion, kb: BaseConocimiento, estacion_prev: Optional[str], linea_prev: Optional[str], params: ParametrosCosto) -> Tuple[float, bool]:
    es_trans = kb.es_transbordo(estacion_prev, linea_prev, con.u, con.linea)
    costo = con.minutos + (params.penalizacion_transbordo if es_trans else 0.0)
    return costo, es_trans

# ========================
# Búsquedas (BFS/Dijkstra/A*)
# ========================

def reconstruir_camino(padres: Dict[str, Tuple[str, str, float, bool]], origen: str, destino: str) -> List[Paso]:
    pasos: List[Paso] = []
    actual = destino
    while actual != origen:
        prev, linea, minutos, trans = padres[actual]
        pasos.append(Paso(prev, actual, linea, minutos, trans))
        actual = prev
    pasos.reverse()
    return pasos

def dijkstra(origen: str, destino: str, kb: BaseConocimiento, params: ParametrosCosto) -> PlanRuta:
    dist: Dict[str, float] = defaultdict(lambda: float('inf'))
    dist[origen] = 0.0
    padres: Dict[str, Tuple[str, str, float, bool]] = {}
    pq = [(0.0, origen, None, None)]

    while pq:
        g, u, u_prev, linea_prev = heapq.heappop(pq)
        if g > dist[u]:
            continue
        if u == destino:
            break
        for con in kb.adyacentes(u):
            costo, es_trans = costo_tramo(con, kb, u_prev, linea_prev, params)
            g2 = g + costo
            v = con.v
            if g2 < dist[v]:
                dist[v] = g2
                padres[v] = (u, con.linea, con.minutos, es_trans)
                heapq.heappush(pq, (g2, v, con.u, con.linea))

    pasos = [] if origen == destino else reconstruir_camino(padres, origen, destino)
    total_trans = sum(1 for p in pasos if p.transbordo)
    return PlanRuta(origen, destino, pasos, dist[destino], total_trans)

def bfs(origen: str, destino: str, kb: BaseConocimiento) -> PlanRuta:
    q = deque([origen])
    padres: Dict[str, Tuple[str, str, float, bool]] = {}
    vistos = {origen}
    while q:
        u = q.popleft()
        if u == destino:
            break
        for con in kb.adyacentes(u):
            v = con.v
            if v not in vistos:
                vistos.add(v)
                padres[v] = (u, con.linea, 1.0, False)
                q.append(v)
    pasos = [] if origen == destino else reconstruir_camino(padres, origen, destino)
    return PlanRuta(origen, destino, pasos, float(len(pasos)), 0)

def planear_ruta(origen: str, destino: str, bk: BaseConocimiento, estrategia: str = "dijkstra", params: Optional[ParametrosCosto] = None) -> PlanRuta:
    params = params or ParametrosCosto()
    if estrategia == "bfs":
        return bfs(origen, destino, bk)
    else:
        return dijkstra(origen, destino, bk, params)

# =================
# BK DE EJEMPLO
# =================

def construir_bk_ejemplo() -> BaseConocimiento:
    bk = BaseConocimiento()
    bk.agregar_estacion("A1", ["L1"])
    bk.agregar_estacion("A2", ["L1"])
    bk.agregar_estacion("X", ["L1", "L2"])
    bk.agregar_estacion("B2", ["L2"])
    bk.agregar_estacion("B3", ["L2"])
    bk.agregar_estacion("C1", ["L3"])
    bk.agregar_estacion("C2", ["L3", "L2"])

    bk.agregar_conexion("A1", "A2", "L1", 2)
    bk.agregar_conexion("A2", "X", "L1", 3)
    bk.agregar_conexion("X", "B2", "L2", 4)
    bk.agregar_conexion("B2", "B3", "L2", 2)
    bk.agregar_conexion("B2", "C2", "L2", 3)
    bk.agregar_conexion("C2", "C1", "L3", 4)
    return bk
