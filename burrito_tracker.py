import math
from datetime import datetime, timedelta
from enum import Enum
from typing import List, Optional, Tuple


class Coord:
    def __init__(self, lat: float, lon: float):
        self.lat = lat
        self.lon = lon

class Sample:
    def __init__(self, timestamp: datetime, coord: Coord, speed_ms: float):
        self.timestamp = timestamp
        self.coord = coord
        self.speed_ms = speed_ms

class FuzzyLabel(Enum):
    STOP = "stop"
    WALKING = "walking"
    MOVING = "moving"
    ACCELERATING = "accelerating"
    DEACCELERATING = "deaccelerating"
    UNCERTAIN = "uncertain"

class State(Enum):
    NOT_IN_BUS = "NOT_IN_BUS"
    IN_BUS = "IN_BUS"
    AT_STOP = "AT_STOP"
    WALKING_AWAY = "WALKING_AWAY"

# Configuración de Paraderos 
STOPS = {
    "PT2": Coord(-12.055, -77.085), 
    "PT3": Coord(-12.056, -77.086),
    "Clinica": Coord(-12.058, -77.087),
    ##...

}

def haversine_meters(c1: Coord, c2: Coord) -> float:
    """Calcula distancia en metros entre dos coordenadas."""
    R = 6371000  # Radio tierra en metros
    phi1, phi2 = math.radians(c1.lat), math.radians(c2.lat)
    dphi = math.radians(c2.lat - c1.lat)
    dlambda = math.radians(c2.lon - c1.lon)
    
    a = math.sin(dphi/2)**2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return R * c

def distance_point_to_segment(p: Coord, a: Coord, b: Coord) -> float:
    """Distancia mínima de un punto p a un segmento de línea ab en metros (aprox local)."""
    l2 = haversine_meters(a, b)**2
    if l2 == 0: return haversine_meters(p, a)
    
    # Proyección t
    # Consideramos coordenadas como plano cartesiano local x,y para proyección (aprox)
    t = ((p.lon - a.lon) * (b.lon - a.lon) + (p.lat - a.lat) * (b.lat - a.lat)) / ((b.lon - a.lon)**2 + (b.lat - a.lat)**2)
    t = max(0, min(1, t))
    
    projection = Coord(
        a.lat + t * (b.lat - a.lat),
        a.lon + t * (b.lon - a.lon)
    )
    return haversine_meters(p, projection)

class BurritoTracker:
    def __init__(self):
        
        # Estado de la Máquina
        self.current_state = State.NOT_IN_BUS
        self.last_stop_id: Optional[str] = None
        self.arrival_time_at_stop: Optional[datetime] = None
        self.departure_time_last_stop: Optional[datetime] = None  # Para calcular tiempo de tramo
        
        # Buffers
        self.history_window: List[Sample] = [] # Ventana de ~15 segundos
        self.WINDOW_DURATION_SEC = 15
        
        # Persistencia de STOP (para validar parada estable)
        self.stop_persistence_start: Optional[datetime] = None
        self.stop_persistence_stop_id: Optional[str] = None
        
        # Contador de muestras fuera de ruta (para degradar IN_BUS -> NOT_IN_BUS)
        self.out_of_route_count = 0
        self.OUT_OF_ROUTE_THRESHOLD = 5  # Muestras consecutivas fuera de ruta
        
        # Ruta (Polilínea)
        self.route_polyline = [STOPS["PT2"], STOPS["PT3"], STOPS["Clinica"]] 
        
        # Parámetros / Umbrales
        self.ROUTE_BUFFER_METERS = 40.0
        self.BURRITO_AREA_RADIUS = 50.0 # vs centroide calculado
        self.STOP_RADIUS_METERS = 30.0
        self.STOP_DWELL_MIN_SEC = 5.0 # Tiempo mínimo detenido para considerar paradero
        
        # Lista de usuarios IN_BUS para calcular centroide (producción)
        self.users_in_bus_coords: List[Coord] = []

 
    def is_in_schedule(self, timestamp: datetime) -> bool:
        """Lunes-Viernes 7-22h, Sábado 7-13h."""
        weekday = timestamp.weekday() # 0=Mon, 6=Sun
        hour = timestamp.hour
        
        if weekday == 6: return False # Domingo
        
        start_hour = 7
        end_hour = 22 if weekday < 5 else 13 # L-V vs Sab
        
        return start_hour <= hour < end_hour

    def point_in_route_area(self, coord: Coord) -> bool:
        """Verifica si está dentro del corredor de la ruta (40m)."""
        min_dist = float('inf')
        for i in range(len(self.route_polyline) - 1):
            dist = distance_point_to_segment(coord, self.route_polyline[i], self.route_polyline[i+1])
            if dist < min_dist:
                min_dist = dist
        
        return min_dist <= self.ROUTE_BUFFER_METERS

    def is_in_burrito_area(self, estimated_centroid: Optional[Coord], user_coord: Coord) -> bool:
        """Verifica si el usuario está cerca del consenso de posición del bus."""
        if estimated_centroid is None:
            return True # Si no hay estimación previa, somos agnósticos (o el primer usuario)
        return haversine_meters(estimated_centroid, user_coord) <= self.BURRITO_AREA_RADIUS

    def get_nearest_stop(self, coord: Coord) -> Optional[str]:
        """Devuelve ID del paradero si está dentro del radio, sino None."""
        for stop_id, stop_coord in STOPS.items():
            if haversine_meters(coord, stop_coord) <= self.STOP_RADIUS_METERS:
                return stop_id
        return None

    def calculate_burrito_centroid(self, user_coords: List[Coord]) -> Optional[Coord]:
        """Calcula el centroide promedio de usuarios IN_BUS (estimación del bus)."""
        if not user_coords:
            return None
        avg_lat = sum(c.lat for c in user_coords) / len(user_coords)
        avg_lon = sum(c.lon for c in user_coords) / len(user_coords)
        return Coord(avg_lat, avg_lon)

    def update_users_in_bus(self, user_coord: Coord, is_in_bus: bool):
        """Actualiza la lista de coords de usuarios IN_BUS para calcular centroide."""
        # En producción, cada usuario tendría su ID y actualizaríamos su coord
        # Aquí simplificamos: si está en bus, agregamos; si no, limpiamos
        if is_in_bus:
            self.users_in_bus_coords.append(user_coord)
            # Mantener solo las últimas N coords para evitar memoria infinita
            if len(self.users_in_bus_coords) > 50:
                self.users_in_bus_coords = self.users_in_bus_coords[-50:]
        # El centroide se calcula con calculate_burrito_centroid cuando se necesite


    def calculate_fuzzy_speed(self) -> FuzzyLabel:
        if not self.history_window:
            return FuzzyLabel.UNCERTAIN

        # Obtener velocidad actual (promedio de las últimas muestras recientes)
        recent_samples = self.history_window[-3:] if len(self.history_window) >= 3 else self.history_window
        current_avg_speed = sum(s.speed_ms for s in recent_samples) / len(recent_samples)
        
        # Si la velocidad actual es muy baja, priorizar STOP aunque haya tendencia
        if current_avg_speed < 0.56:  # ~2 km/h en m/s
            return FuzzyLabel.STOP

        # 1. Análisis de Tendencia (Aceleración)
        mid_point = len(self.history_window) // 2
        old_half = self.history_window[:mid_point]
        new_half = self.history_window[mid_point:]
        
        if not old_half or not new_half:
            avg_speed = sum(s.speed_ms for s in self.history_window) / len(self.history_window)
        else:
            avg_old = sum(s.speed_ms for s in old_half) / len(old_half)
            avg_new = sum(s.speed_ms for s in new_half) / len(new_half)
            delta = avg_new - avg_old
            avg_speed = (avg_old + avg_new) / 2 # Promedio global

            # Umbrales empíricos de aceleración (aprox en m/s por ventana)
            if delta > 1.39: return FuzzyLabel.ACCELERATING  # ~5 km/h en m/s
            if delta < -1.39: return FuzzyLabel.DEACCELERATING  # ~5 km/h en m/s

        # 2. Clasificación por Rangos (Membership simple)
        # Prioridad: Moving > Walking > Stop (para evitar ruido)
        if avg_speed > 2.78:  # ~10 km/h en m/s
            return FuzzyLabel.MOVING
        elif 0.56 <= avg_speed <= 1.67:  # ~2-6 km/h en m/s
            return FuzzyLabel.WALKING
        elif avg_speed < 0.56:  # ~2 km/h en m/s
            return FuzzyLabel.STOP
        
        return FuzzyLabel.UNCERTAIN # Zona gris (ej. ~2.2 m/s)

  
    def process_sample(self, sample: Sample, estimated_burrito_centroid: Optional[Coord] = None):
        # 0. Actualizar Buffer (Sliding Window)
        self.history_window.append(sample)
        # Eliminar muestras viejas (> window duration)
        cutoff = sample.timestamp - timedelta(seconds=self.WINDOW_DURATION_SEC)
        self.history_window = [s for s in self.history_window if s.timestamp > cutoff]

        # 1. Reglas Duras (Early Exit)
        if not self.is_in_schedule(sample.timestamp):
            self.transition_to(State.NOT_IN_BUS, "Fuera de horario")
            self._reset_stop_persistence()
            return

        # Verificar si está en área de ruta
        in_route = self.point_in_route_area(sample.coord)
        
        if not in_route:
            if self.current_state == State.NOT_IN_BUS:
                return # Ignorar
            elif self.current_state == State.IN_BUS:
                # Contar muestras fuera de ruta para degradar si persiste
                self.out_of_route_count += 1
                if self.out_of_route_count >= self.OUT_OF_ROUTE_THRESHOLD:
                    self.transition_to(State.NOT_IN_BUS, "Fuera de ruta por tiempo prolongado")
                    self._reset_stop_persistence()
                    self.out_of_route_count = 0
                return
        else:
            # Reset contador si vuelve a la ruta
            self.out_of_route_count = 0
        
        # 2. Calcular Fuzzy Label
        fuzzy_label = self.calculate_fuzzy_speed()
        nearest_stop_id = self.get_nearest_stop(sample.coord)

        # 3. Lógica de Transiciones
        
        # --- CASO: NOT_IN_BUS -> IN_BUS ---
        if self.current_state == State.NOT_IN_BUS:
            if in_route and \
               fuzzy_label in [FuzzyLabel.MOVING, FuzzyLabel.ACCELERATING] and \
               self.is_in_burrito_area(estimated_burrito_centroid, sample.coord):
                
                self.transition_to(State.IN_BUS, "Inicio de viaje detectado")
                self.update_users_in_bus(sample.coord, True)

        # --- CASO: IN_BUS -> AT_STOP (con persistencia y uso de DEACCELERATING) ---
        elif self.current_state == State.IN_BUS:
            self.update_users_in_bus(sample.coord, True)
            
            if nearest_stop_id:
                # Fase 1: Detectar que está llegando (DEACCELERATING cerca de paradero)
                if fuzzy_label == FuzzyLabel.DEACCELERATING:
                    print(f"  [INFO] Llegando a {nearest_stop_id} (desacelerando)")
                
                # Fase 2: Validar STOP con persistencia
                if fuzzy_label == FuzzyLabel.STOP:
                    # Iniciar o continuar conteo de persistencia
                    if self.stop_persistence_stop_id != nearest_stop_id:
                        # Nuevo paradero, reiniciar conteo
                        self.stop_persistence_start = sample.timestamp
                        self.stop_persistence_stop_id = nearest_stop_id
                    
                    # Verificar si ya pasó el tiempo mínimo de parada
                    if self.stop_persistence_start is None:
                        self.stop_persistence_start = sample.timestamp
                    elapsed = (sample.timestamp - self.stop_persistence_start).total_seconds()

                    if elapsed >= self.STOP_DWELL_MIN_SEC:
                        self.transition_to(State.AT_STOP, f"Llegada confirmada a {nearest_stop_id} (STOP estable {elapsed:.1f}s)")
                        self.last_stop_id = nearest_stop_id
                        self.arrival_time_at_stop = self.stop_persistence_start  # Inicio real del STOP
                        
                        # Calcular tiempo de tramo si venimos de otro paradero
                        if self.departure_time_last_stop is not None and self.arrival_time_at_stop is not None:
                            travel_time = (self.arrival_time_at_stop - self.departure_time_last_stop).total_seconds()
                            print(f" >>> DATO LIMPIO: Tiempo de tramo -> {nearest_stop_id}: {travel_time:.1f}s")
                            self.register_event("SEGMENT", f"-> {nearest_stop_id}", sample.timestamp, travel_time=travel_time)
                        
                        # REGISTRAR LLEGADA
                        self.register_event("ARRIVAL", nearest_stop_id, sample.timestamp)
                        self._reset_stop_persistence()
                else:
                    # Si no es STOP, reiniciar persistencia
                    if fuzzy_label not in [FuzzyLabel.DEACCELERATING]:
                        self._reset_stop_persistence()

        # --- CASO: AT_STOP -> IN_BUS (Salida) ---
        elif self.current_state == State.AT_STOP:
            # Si sigue en el mismo paradero
            if nearest_stop_id == self.last_stop_id:
                if fuzzy_label in [FuzzyLabel.ACCELERATING, FuzzyLabel.MOVING]:
                    # El bus arranca
                    self.transition_to(State.IN_BUS, f"Salida de {self.last_stop_id}")
                    
                    # Guardar tiempo de salida para calcular tramo al siguiente paradero
                    self.departure_time_last_stop = sample.timestamp
                    
                    # REGISTRAR SALIDA Y CALCULAR TIEMPO DE PARADA
                    dwell_time = (sample.timestamp - self.arrival_time_at_stop).total_seconds() if self.arrival_time_at_stop else 0
                    print(f" >>> DATO LIMPIO: Tiempo en parada {self.last_stop_id}: {dwell_time:.1f}s")
                    if self.last_stop_id:
                        self.register_event("DEPARTURE", self.last_stop_id, sample.timestamp, dwell_time=dwell_time)
                    
                    self.update_users_in_bus(sample.coord, True)
            
            # --- CASO: AT_STOP -> WALKING_AWAY (Bajada de pasajero) ---
            elif nearest_stop_id is None: 
                # Ya no está en el radio del paradero
                if fuzzy_label == FuzzyLabel.WALKING:
                    self.transition_to(State.WALKING_AWAY, "Usuario se bajó y camina")
                    self.update_users_in_bus(sample.coord, False)
                elif fuzzy_label == FuzzyLabel.MOVING:
                    # Salió del radio muy rápido (bus en movimiento), asumir que sigue en bus
                    self.transition_to(State.IN_BUS, "Salió de radio (bus en marcha)")
                    self.departure_time_last_stop = sample.timestamp
                    self.update_users_in_bus(sample.coord, True)

        # --- CASO: WALKING_AWAY ---
        elif self.current_state == State.WALKING_AWAY:
            # Usuario descartado temporalmente, podría volver a NOT_IN_BUS
            if fuzzy_label == FuzzyLabel.STOP:
                self.transition_to(State.NOT_IN_BUS, "Usuario detenido, fin de tracking")

    def _reset_stop_persistence(self):
        """Reinicia el estado de persistencia de STOP."""
        self.stop_persistence_start = None
        self.stop_persistence_stop_id = None

    def transition_to(self, new_state: State, reason: str):
        if self.current_state != new_state:
            print(f"[{datetime.now().time()}] Cambio de estado: {self.current_state.name} -> {new_state.name} ({reason})")
            self.current_state = new_state


    def register_event(self, event_type: str, stop_id: str, ts: datetime, 
                       dwell_time: Optional[float] = None, travel_time: Optional[float] = None):
        """
        Aquí se acumulan los datos limpios para envío batch al servidor.
        """
        payload: dict = {
            "event": event_type,
            "stop_id": stop_id,
            "timestamp": ts.isoformat(),
            # "bus_id": "estimated_burrito_1" 
        }
        if dwell_time is not None:
            payload["dwell_time_sec"] = round(dwell_time, 1)
        if travel_time is not None:
            payload["travel_time_sec"] = round(travel_time, 1)
            
        print(f" [DB REGISTER] {payload}")
        # En producción: self.batch_buffer.append(payload)


if __name__ == "__main__":
    tracker = BurritoTracker()
    
    # Simulación de secuencia de eventos
    base_time = datetime(2023, 11, 20, 8, 0, 0)
    
    # Escenario completo: PT2 -> PT3 -> Clinica para demostrar tiempos de tramo
    # Más samples para que el promedio de la ventana refleje mejor el estado
    samples_scenario = [
        # (offset_seconds, lat, lon, speed_ms, description)
        # --- En PT2 (usuario esperando, no en bus aún) ---
        (0,  -12.055, -77.085, 0,  "Parado en PT2"),
        (2,  -12.055, -77.085, 0,  "Sigue parado en PT2"),
        (4,  -12.055, -77.085, 0,  "Sigue parado en PT2"),
        (6,  -12.055, -77.085, 5,  "Bus llega, empieza a moverse"),
        (8,  -12.055, -77.085, 12, "Acelerando"),
        (10, -12.055, -77.085, 20, "Acelerando más"),
        (12, -12.055, -77.085, 25, "En movimiento"),
        
        # --- Viaje PT2 -> PT3 ---
        (14, -12.0551, -77.0851, 28, "En movimiento hacia PT3"),
        (16, -12.0553, -77.0853, 30, "En movimiento hacia PT3"),
        (18, -12.0555, -77.0855, 28, "En movimiento hacia PT3"),
        (20, -12.0557, -77.0857, 25, "Acercándose a PT3"),
        
        # --- Llegando a PT3 ---
        (22, -12.056, -77.086, 15, "Desacelerando cerca de PT3"),
        (24, -12.056, -77.086, 8,  "Frenando en PT3"),
        (26, -12.056, -77.086, 3,  "Casi detenido en PT3"),
        (28, -12.056, -77.086, 0,  "Detenido en PT3"),
        (30, -12.056, -77.086, 0,  "Sigue detenido en PT3"),
        (32, -12.056, -77.086, 0,  "Sigue detenido en PT3"),
        (34, -12.056, -77.086, 0,  "Sigue detenido en PT3 (5s+)"),
        (36, -12.056, -77.086, 0,  "Sigue detenido en PT3"),
        
        # --- Salida de PT3 ---
        (38, -12.056, -77.086, 5,  "Arranca desde PT3"),
        (40, -12.056, -77.086, 15, "Acelerando"),
        (42, -12.056, -77.086, 25, "En movimiento"),
        
        # --- Viaje PT3 -> Clinica ---
        (44, -12.0565, -77.0863, 28, "En movimiento hacia Clinica"),
        (46, -12.057, -77.0865, 30, "En movimiento hacia Clinica"),
        (48, -12.0575, -77.0868, 28, "En movimiento hacia Clinica"),
        
        # --- Llegando a Clinica ---
        (50, -12.058, -77.087, 15, "Desacelerando cerca de Clinica"),
        (52, -12.058, -77.087, 8,  "Frenando en Clinica"),
        (54, -12.058, -77.087, 3,  "Casi detenido en Clinica"),
        (56, -12.058, -77.087, 0,  "Detenido en Clinica"),
        (58, -12.058, -77.087, 0,  "Sigue detenido en Clinica"),
        (60, -12.058, -77.087, 0,  "Sigue detenido en Clinica"),
        (62, -12.058, -77.087, 0,  "Sigue detenido en Clinica"),
        (64, -12.058, -77.087, 0,  "Sigue detenido en Clinica"),
        (66, -12.058, -77.087, 0,  "Sigue detenido en Clinica (10s+)"),
    ]

    print("--- INICIANDO SIMULACIÓN COMPLETA ---")
    print("Ruta: PT2 -> PT3 -> Clinica\n")
    
    for offset, lat, lon, spd, desc in samples_scenario:
        ts = base_time + timedelta(seconds=offset)
        s = Sample(ts, Coord(lat, lon), spd)
        print(f"\n[t={offset:3d}s] {desc} (Vel: {spd}m/s)")
        
        # Usar el centroide calculado dinámicamente 
        centroid = tracker.calculate_burrito_centroid(tracker.users_in_bus_coords)
        if centroid is None:
            centroid = Coord(lat, lon)  # Fallback para primer usuario
        
        tracker.process_sample(s, estimated_burrito_centroid=centroid)
    
    print("\n\n--- RESUMEN ---")
    print(f"Estado final: {tracker.current_state.name}")
    print(f"Último paradero: {tracker.last_stop_id}")