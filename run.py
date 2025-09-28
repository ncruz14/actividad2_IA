import argparse
from src.route_engine import construir_bk_ejemplo, planear_ruta, ParametrosCosto

def main():
    parser = argparse.ArgumentParser(description="Planificador de rutas basado en reglas")
    parser.add_argument("--origen", required=True, help="Estación origen")
    parser.add_argument("--destino", required=True, help="Estación destino")
    parser.add_argument("--estrategia", default="dijkstra", choices=["dijkstra","bfs"], help="Estrategia de búsqueda")
    parser.add_argument("--penalizacion_transbordo", type=float, default=4.0, help="Minutos de penalización por transbordo")
    args = parser.parse_args()

    bk = construir_bk_ejemplo()
    plan = planear_ruta(args.origen, args.destino, bk, estrategia=args.estrategia, params=ParametrosCosto(args.penalizacion_transbordo))
    plan.imprimir()

if __name__ == "__main__":
    main()
