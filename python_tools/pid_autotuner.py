#!/usr/bin/env python3
"""
PID Auto-Tuner with AI/Optimization
====================================
Este script realiza auto-tuning del PID usando diferentes metodos:
1. Ziegler-Nichols (clasico)
2. Optimizacion Bayesiana (optuna)
3. Algoritmo Genetico (scipy)
4. Gradient-free optimization

Uso:
    python pid_autotuner.py --port COM3 --method bayesian
    python pid_autotuner.py --port COM3 --method genetic
    python pid_autotuner.py --port COM3 --method ziegler

El script:
    1. Envia setpoints de velocidad al STM32
    2. Mide la respuesta (overshoot, tiempo de establecimiento, error)
    3. Ajusta Kp, Ki, Kd para minimizar una funcion de costo
    4. Itera hasta encontrar los mejores parametros
"""

import serial
import time
import argparse
import numpy as np
import matplotlib.pyplot as plt
from typing import List, Tuple, Optional, Dict
from dataclasses import dataclass
import json
from scipy.optimize import minimize, differential_evolution
import warnings
warnings.filterwarnings('ignore')

# Intentar importar optuna para optimizacion bayesiana
try:
    import optuna
    optuna.logging.set_verbosity(optuna.logging.WARNING)
    OPTUNA_AVAILABLE = True
except ImportError:
    OPTUNA_AVAILABLE = False
    print("Optuna no instalado. Instalar con: pip install optuna")


@dataclass
class StepResponse:
    """Respuesta a un escalon de velocidad"""
    times: np.ndarray
    velocities: np.ndarray
    setpoint: float

    # Metricas calculadas
    rise_time: float = 0.0        # Tiempo de subida (10% a 90%)
    settling_time: float = 0.0    # Tiempo de establecimiento (2% banda)
    overshoot: float = 0.0        # Sobrepaso porcentual
    steady_state_error: float = 0.0  # Error en estado estable
    iae: float = 0.0              # Integral del error absoluto
    itae: float = 0.0             # Integral del tiempo * error absoluto


class MotorSerial:
    """Comunicacion serial con STM32"""

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 0.5):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None

    def connect(self) -> bool:
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout
            )
            time.sleep(2)
            self.ser.reset_input_buffer()
            print(f"Conectado a {self.port}")

            response = self.read_line()
            if response:
                print(f"STM32: {response}")
            return True
        except serial.SerialException as e:
            print(f"Error conectando: {e}")
            return False

    def disconnect(self):
        if self.ser and self.ser.is_open:
            self.send_command("EM:0")
            self.send_command("S:0")
            self.ser.close()

    def send_command(self, cmd: str) -> str:
        if not self.ser:
            return ""
        self.ser.write(f"{cmd}\r\n".encode())
        time.sleep(0.02)
        return self.read_line()

    def read_line(self) -> str:
        if not self.ser:
            return ""
        try:
            return self.ser.readline().decode().strip()
        except:
            return ""

    def enable_motor(self):
        self.send_command("EM:1")

    def disable_motor(self):
        self.send_command("EM:0")

    def set_velocity(self, vel: float):
        self.send_command(f"S:{vel:.2f}")

    def set_pid(self, kp: float, ki: float, kd: float):
        self.send_command(f"KP:{kp:.6f}")
        self.send_command(f"KI:{ki:.6f}")
        self.send_command(f"KD:{kd:.6f}")

    def reset_pid(self):
        self.send_command("PR")

    def enable_pid(self, enable: bool = True):
        self.send_command(f"EP:{1 if enable else 0}")

    def start_streaming(self):
        self.send_command("SS:1")

    def stop_streaming(self):
        self.send_command("SS:0")

    def read_telemetry(self) -> Optional[Dict]:
        line = self.read_line()
        if not line.startswith("T:"):
            return None
        parts = line[2:].split(",")
        if len(parts) >= 6:
            return {
                'timestamp': int(parts[0]),
                'velocity': float(parts[1]),
                'setpoint': float(parts[2]),
                'voltage': float(parts[3]),
                'pwm': int(parts[4]),
                'error': float(parts[5])
            }
        return None


class PIDAutoTuner:
    """Auto-tuner del PID"""

    def __init__(self, motor: MotorSerial):
        self.motor = motor

        # Rangos de busqueda para los parametros PID
        self.kp_range = (0.01, 5.0)
        self.ki_range = (0.001, 2.0)
        self.kd_range = (0.0, 0.5)

        # Parametros del test
        self.test_velocity = 100.0      # mm/s - velocidad objetivo
        self.test_duration = 3.0        # segundos
        self.settle_threshold = 0.02    # 2% para settling time

        # Pesos de la funcion de costo
        self.weight_overshoot = 2.0
        self.weight_settling = 1.0
        self.weight_iae = 1.0
        self.weight_steady_error = 3.0

        # Historial
        self.history: List[Tuple[Tuple[float, float, float], float, StepResponse]] = []
        self.best_params = (0.5, 0.1, 0.01)
        self.best_cost = float('inf')

    def measure_step_response(self, kp: float, ki: float, kd: float,
                               verbose: bool = False) -> Optional[StepResponse]:
        """
        Mide la respuesta del sistema a un escalon de velocidad
        con los parametros PID dados.
        """
        # Configurar PID
        self.motor.set_pid(kp, ki, kd)
        self.motor.reset_pid()
        self.motor.enable_motor()
        self.motor.enable_pid(True)

        # Asegurar motor detenido
        self.motor.set_velocity(0)
        time.sleep(0.5)

        # Iniciar captura
        times = []
        velocities = []

        self.motor.start_streaming()
        self.motor.ser.reset_input_buffer()

        # Aplicar escalon
        start_time = time.time()
        self.motor.set_velocity(self.test_velocity)

        # Capturar respuesta
        while time.time() - start_time < self.test_duration:
            data = self.motor.read_telemetry()
            if data:
                t = time.time() - start_time
                times.append(t)
                velocities.append(data['velocity'])

        self.motor.stop_streaming()
        self.motor.set_velocity(0)

        if len(times) < 20:
            if verbose:
                print(f"  Pocas muestras: {len(times)}")
            return None

        # Crear respuesta
        response = StepResponse(
            times=np.array(times),
            velocities=np.array(velocities),
            setpoint=self.test_velocity
        )

        # Calcular metricas
        self._calculate_metrics(response)

        if verbose:
            print(f"  Overshoot: {response.overshoot:.1f}%")
            print(f"  Settling time: {response.settling_time:.3f}s")
            print(f"  Steady error: {response.steady_state_error:.2f} mm/s")
            print(f"  IAE: {response.iae:.2f}")

        return response

    def _calculate_metrics(self, response: StepResponse):
        """Calcula metricas de la respuesta"""
        vel = response.velocities
        t = response.times
        sp = response.setpoint

        # Valor maximo (para overshoot)
        vel_max = np.max(vel)
        if sp > 0:
            response.overshoot = max(0, (vel_max - sp) / sp * 100)

        # Valor final (promedio del ultimo 20%)
        final_samples = int(len(vel) * 0.2)
        vel_final = np.mean(vel[-final_samples:]) if final_samples > 0 else vel[-1]
        response.steady_state_error = abs(sp - vel_final)

        # Tiempo de establecimiento (dentro del 2% del setpoint)
        tolerance = sp * self.settle_threshold
        settled = np.abs(vel - sp) < tolerance

        # Encontrar el ultimo momento donde NO estaba establecido
        not_settled_indices = np.where(~settled)[0]
        if len(not_settled_indices) > 0:
            last_not_settled = not_settled_indices[-1]
            if last_not_settled < len(t) - 1:
                response.settling_time = t[last_not_settled]
            else:
                response.settling_time = t[-1]  # Nunca se establecio
        else:
            response.settling_time = t[0]  # Siempre establecido

        # Rise time (10% a 90% del setpoint)
        target_10 = sp * 0.1
        target_90 = sp * 0.9

        idx_10 = np.where(vel >= target_10)[0]
        idx_90 = np.where(vel >= target_90)[0]

        if len(idx_10) > 0 and len(idx_90) > 0:
            response.rise_time = t[idx_90[0]] - t[idx_10[0]]

        # IAE - Integral del error absoluto
        dt = np.diff(t, prepend=t[0])
        errors = np.abs(sp - vel)
        response.iae = np.sum(errors * dt)

        # ITAE - Integral del tiempo por error absoluto
        response.itae = np.sum(t * errors * dt)

    def cost_function(self, params: Tuple[float, float, float],
                      verbose: bool = False) -> float:
        """
        Funcion de costo a minimizar.
        Combina overshoot, settling time, error estable e IAE.
        """
        kp, ki, kd = params

        if verbose:
            print(f"\nProbando: Kp={kp:.4f}, Ki={ki:.4f}, Kd={kd:.4f}")

        response = self.measure_step_response(kp, ki, kd, verbose)

        if response is None:
            return 1000.0  # Penalizacion alta

        # Calcular costo
        cost = (
            self.weight_overshoot * response.overshoot +
            self.weight_settling * response.settling_time * 10 +
            self.weight_iae * response.iae / self.test_velocity +
            self.weight_steady_error * response.steady_state_error
        )

        # Guardar en historial
        self.history.append(((kp, ki, kd), cost, response))

        # Actualizar mejor
        if cost < self.best_cost:
            self.best_cost = cost
            self.best_params = (kp, ki, kd)
            if verbose:
                print(f"  *** Nuevo mejor! Costo: {cost:.2f}")

        return cost

    def tune_ziegler_nichols(self) -> Tuple[float, float, float]:
        """
        Metodo de Ziegler-Nichols (oscilacion sostenida)
        Encuentra Ku (ganancia ultima) y Tu (periodo ultimo)
        """
        print("\n" + "="*60)
        print("ZIEGLER-NICHOLS: Buscando ganancia critica...")
        print("="*60)

        self.motor.enable_motor()
        self.motor.enable_pid(True)

        # Buscar ganancia critica (donde empieza a oscilar)
        kp_test = 0.1
        ku = 0.0
        tu = 0.0

        while kp_test < 10.0:
            print(f"\nProbando Kp = {kp_test:.2f}...")
            self.motor.set_pid(kp_test, 0.0, 0.0)
            self.motor.reset_pid()

            # Aplicar setpoint y observar
            self.motor.set_velocity(self.test_velocity)
            time.sleep(0.5)

            self.motor.start_streaming()
            velocities = []
            times = []
            start = time.time()

            while time.time() - start < 3.0:
                data = self.motor.read_telemetry()
                if data:
                    times.append(time.time() - start)
                    velocities.append(data['velocity'])

            self.motor.stop_streaming()
            self.motor.set_velocity(0)

            if len(velocities) > 50:
                vel = np.array(velocities)

                # Detectar oscilacion (varianza alta en la segunda mitad)
                half = len(vel) // 2
                var_first = np.var(vel[:half])
                var_second = np.var(vel[half:])

                # Detectar cruces por el setpoint
                crossings = np.where(np.diff(np.sign(vel - self.test_velocity)))[0]

                print(f"  Varianza: {var_second:.2f}, Cruces: {len(crossings)}")

                if len(crossings) >= 4:
                    # Oscilacion detectada!
                    ku = kp_test

                    # Calcular periodo de oscilacion
                    t = np.array(times)
                    periods = np.diff(t[crossings[::2]])  # Cada dos cruces
                    if len(periods) > 0:
                        tu = np.mean(periods) * 2  # Periodo completo

                    print(f"\n*** Oscilacion detectada!")
                    print(f"    Ku = {ku:.4f}")
                    print(f"    Tu = {tu:.4f} s")
                    break

            kp_test *= 1.5

        self.motor.disable_motor()

        if ku == 0:
            print("No se pudo encontrar oscilacion. Usando valores por defecto.")
            return (0.5, 0.1, 0.01)

        # Formulas de Ziegler-Nichols para PID
        kp = 0.6 * ku
        ki = 2.0 * kp / tu if tu > 0 else 0.0
        kd = kp * tu / 8.0 if tu > 0 else 0.0

        print(f"\nParametros Ziegler-Nichols:")
        print(f"  Kp = {kp:.4f}")
        print(f"  Ki = {ki:.4f}")
        print(f"  Kd = {kd:.4f}")

        return (kp, ki, kd)

    def tune_bayesian(self, n_trials: int = 30) -> Tuple[float, float, float]:
        """
        Auto-tuning usando optimizacion Bayesiana (Optuna)
        """
        if not OPTUNA_AVAILABLE:
            print("Optuna no disponible. Usando metodo genetico.")
            return self.tune_genetic()

        print("\n" + "="*60)
        print(f"OPTIMIZACION BAYESIANA: {n_trials} trials")
        print("="*60)

        def objective(trial):
            kp = trial.suggest_float('kp', *self.kp_range, log=True)
            ki = trial.suggest_float('ki', *self.ki_range, log=True)
            kd = trial.suggest_float('kd', *self.kd_range)

            cost = self.cost_function((kp, ki, kd), verbose=True)
            return cost

        study = optuna.create_study(direction='minimize')
        study.optimize(objective, n_trials=n_trials, show_progress_bar=True)

        best = study.best_params
        return (best['kp'], best['ki'], best['kd'])

    def tune_genetic(self, generations: int = 20,
                     population: int = 10) -> Tuple[float, float, float]:
        """
        Auto-tuning usando algoritmo genetico (differential evolution)
        """
        print("\n" + "="*60)
        print(f"ALGORITMO GENETICO: {generations} generaciones")
        print("="*60)

        bounds = [self.kp_range, self.ki_range, self.kd_range]

        iteration = [0]
        def callback(xk, convergence):
            iteration[0] += 1
            print(f"\nGeneracion {iteration[0]}: Mejor costo = {self.best_cost:.2f}")
            print(f"  Params: Kp={self.best_params[0]:.4f}, Ki={self.best_params[1]:.4f}, Kd={self.best_params[2]:.4f}")

        result = differential_evolution(
            lambda x: self.cost_function(tuple(x), verbose=True),
            bounds,
            maxiter=generations,
            popsize=population,
            callback=callback,
            seed=42,
            polish=False,
            disp=True
        )

        return tuple(result.x)

    def tune_gradient_free(self, max_iter: int = 50) -> Tuple[float, float, float]:
        """
        Optimizacion Nelder-Mead (simplex)
        """
        print("\n" + "="*60)
        print(f"NELDER-MEAD: {max_iter} iteraciones")
        print("="*60)

        # Punto inicial
        x0 = [0.5, 0.1, 0.01]

        result = minimize(
            lambda x: self.cost_function(tuple(x), verbose=True),
            x0,
            method='Nelder-Mead',
            options={
                'maxiter': max_iter,
                'xatol': 0.01,
                'fatol': 0.1,
                'disp': True
            }
        )

        return tuple(result.x)

    def plot_history(self, save_path: Optional[str] = None):
        """Graficar historial de optimizacion"""
        if not self.history:
            print("No hay historial para graficar")
            return

        fig, axes = plt.subplots(2, 2, figsize=(14, 10))

        # 1. Costo vs iteracion
        ax1 = axes[0, 0]
        costs = [h[1] for h in self.history]
        ax1.plot(costs, 'b.-')
        ax1.set_xlabel('Iteracion')
        ax1.set_ylabel('Costo')
        ax1.set_title('Evolucion del Costo')
        ax1.grid(True, alpha=0.3)

        # Marcar minimo
        min_idx = np.argmin(costs)
        ax1.axhline(y=costs[min_idx], color='r', linestyle='--', alpha=0.5)
        ax1.scatter([min_idx], [costs[min_idx]], color='r', s=100, zorder=5)

        # 2. Parametros vs iteracion
        ax2 = axes[0, 1]
        kps = [h[0][0] for h in self.history]
        kis = [h[0][1] for h in self.history]
        kds = [h[0][2] for h in self.history]

        ax2.plot(kps, 'r.-', label='Kp')
        ax2.plot(kis, 'g.-', label='Ki')
        ax2.plot(kds, 'b.-', label='Kd')
        ax2.set_xlabel('Iteracion')
        ax2.set_ylabel('Valor')
        ax2.set_title('Evolucion de Parametros')
        ax2.legend()
        ax2.grid(True, alpha=0.3)

        # 3. Mejor respuesta al escalon
        ax3 = axes[1, 0]
        best_response = self.history[min_idx][2]
        ax3.plot(best_response.times, best_response.velocities, 'b-', linewidth=2)
        ax3.axhline(y=best_response.setpoint, color='r', linestyle='--',
                    label=f'Setpoint: {best_response.setpoint:.0f} mm/s')
        ax3.fill_between(best_response.times,
                         best_response.setpoint * 0.98,
                         best_response.setpoint * 1.02,
                         alpha=0.2, color='green', label='Banda 2%')
        ax3.set_xlabel('Tiempo (s)')
        ax3.set_ylabel('Velocidad (mm/s)')
        ax3.set_title(f'Mejor Respuesta (Kp={self.best_params[0]:.3f}, Ki={self.best_params[1]:.3f}, Kd={self.best_params[2]:.4f})')
        ax3.legend()
        ax3.grid(True, alpha=0.3)

        # 4. Metricas de la mejor respuesta
        ax4 = axes[1, 1]
        metrics = ['Overshoot\n(%)', 'Settling\n(s)', 'SS Error\n(mm/s)', 'IAE']
        values = [
            best_response.overshoot,
            best_response.settling_time,
            best_response.steady_state_error,
            best_response.iae
        ]
        bars = ax4.bar(metrics, values, color=['#ff9999', '#99ff99', '#9999ff', '#ffff99'])
        ax4.set_ylabel('Valor')
        ax4.set_title('Metricas de la Mejor Respuesta')

        # Agregar valores sobre las barras
        for bar, val in zip(bars, values):
            ax4.text(bar.get_x() + bar.get_width()/2, bar.get_height(),
                    f'{val:.2f}', ha='center', va='bottom')

        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=150)
            print(f"\nGrafico guardado en: {save_path}")

        plt.show()

    def save_results(self, filepath: str):
        """Guardar resultados"""
        results = {
            'best_params': {
                'Kp': self.best_params[0],
                'Ki': self.best_params[1],
                'Kd': self.best_params[2]
            },
            'best_cost': self.best_cost,
            'test_velocity': self.test_velocity,
            'history': [
                {
                    'params': {'Kp': h[0][0], 'Ki': h[0][1], 'Kd': h[0][2]},
                    'cost': h[1],
                    'metrics': {
                        'overshoot': h[2].overshoot,
                        'settling_time': h[2].settling_time,
                        'steady_state_error': h[2].steady_state_error,
                        'iae': h[2].iae
                    }
                }
                for h in self.history
            ]
        }

        with open(filepath, 'w') as f:
            json.dump(results, f, indent=2)

        print(f"Resultados guardados en: {filepath}")

    def apply_best_to_stm32(self):
        """Aplicar mejores parametros al STM32"""
        print(f"\nAplicando al STM32:")
        print(f"  KP:{self.best_params[0]:.6f}")
        print(f"  KI:{self.best_params[1]:.6f}")
        print(f"  KD:{self.best_params[2]:.6f}")

        self.motor.set_pid(*self.best_params)
        print("Parametros aplicados!")


def main():
    parser = argparse.ArgumentParser(description='PID Auto-Tuner')
    parser.add_argument('--port', '-p', type=str, required=True,
                        help='Puerto serial')
    parser.add_argument('--method', '-m', type=str,
                        choices=['ziegler', 'bayesian', 'genetic', 'simplex'],
                        default='bayesian',
                        help='Metodo de tuning (default: bayesian)')
    parser.add_argument('--velocity', '-v', type=float, default=100.0,
                        help='Velocidad de prueba en mm/s (default: 100)')
    parser.add_argument('--iterations', '-i', type=int, default=30,
                        help='Numero de iteraciones/trials (default: 30)')
    parser.add_argument('--output', '-o', type=str, default='pid_tuning_results.json',
                        help='Archivo de salida')
    parser.add_argument('--apply', '-a', action='store_true',
                        help='Aplicar resultados al STM32')

    args = parser.parse_args()

    motor = MotorSerial(args.port)
    if not motor.connect():
        return

    try:
        tuner = PIDAutoTuner(motor)
        tuner.test_velocity = args.velocity

        # Ejecutar metodo seleccionado
        if args.method == 'ziegler':
            best = tuner.tune_ziegler_nichols()
        elif args.method == 'bayesian':
            best = tuner.tune_bayesian(args.iterations)
        elif args.method == 'genetic':
            best = tuner.tune_genetic(args.iterations)
        else:  # simplex
            best = tuner.tune_gradient_free(args.iterations)

        print("\n" + "="*60)
        print("RESULTADOS FINALES")
        print("="*60)
        print(f"Mejor Kp: {best[0]:.6f}")
        print(f"Mejor Ki: {best[1]:.6f}")
        print(f"Mejor Kd: {best[2]:.6f}")
        print(f"Costo final: {tuner.best_cost:.2f}")

        # Guardar y graficar
        tuner.save_results(args.output)

        plot_path = args.output.replace('.json', '_plot.png')
        tuner.plot_history(plot_path)

        if args.apply:
            tuner.apply_best_to_stm32()

    finally:
        motor.disable_motor()
        motor.disconnect()


if __name__ == "__main__":
    main()
