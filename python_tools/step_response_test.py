#!/usr/bin/env python3
"""
Step Response Test - Captura respuesta a múltiples escalones
============================================================
Captura datos de velocidad durante cambios de setpoint y genera gráficos.

Uso:
    python step_response_test.py --port COM12
    python step_response_test.py --port COM12 --steps 0,300,500,200,400,0
"""

import serial
import time
import argparse
import numpy as np
import matplotlib.pyplot as plt
from typing import List, Optional
from dataclasses import dataclass
import json


@dataclass
class StepData:
    """Datos de un escalón"""
    setpoint: float
    times: List[float]
    velocities: List[float]
    voltages: List[float]
    errors: List[float]


class StepResponseCapture:
    def __init__(self, port: str):
        self.port = port
        self.ser: Optional[serial.Serial] = None
        self.data: List[StepData] = []

    def connect(self) -> bool:
        try:
            self.ser = serial.Serial(port=self.port, baudrate=115200, timeout=0.1)
            time.sleep(2)
            self.ser.reset_input_buffer()
            print(f"Conectado a {self.port}")
            # Leer mensaje de bienvenida
            for _ in range(5):
                line = self.ser.readline().decode().strip()
                if line:
                    print(f"STM32: {line}")
            return True
        except Exception as e:
            print(f"Error: {e}")
            return False

    def disconnect(self):
        if self.ser:
            self.send_cmd("SS:0")
            self.send_cmd("S:0")
            self.send_cmd("EM:0")
            self.ser.close()
            print("Desconectado")

    def send_cmd(self, cmd: str) -> str:
        if not self.ser:
            return ""
        self.ser.write(f"{cmd}\r\n".encode())
        time.sleep(0.02)
        try:
            return self.ser.readline().decode().strip()
        except:
            return ""

    def read_telemetry(self) -> Optional[dict]:
        if not self.ser:
            return None
        try:
            line = self.ser.readline().decode().strip()
            if line.startswith("T:"):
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
        except:
            pass
        return None

    def capture_step(self, setpoint: float, duration: float = 3.0) -> StepData:
        """Captura datos durante un escalón"""
        print(f"\n  Setpoint: {setpoint} mm/s durante {duration}s...")

        step_data = StepData(
            setpoint=setpoint,
            times=[],
            velocities=[],
            voltages=[],
            errors=[]
        )

        # Aplicar setpoint
        self.send_cmd(f"S:{setpoint}")
        self.ser.reset_input_buffer()

        start_time = time.time()

        while time.time() - start_time < duration:
            data = self.read_telemetry()
            if data:
                t = time.time() - start_time
                step_data.times.append(t)
                step_data.velocities.append(data['velocity'])
                step_data.voltages.append(data['voltage'])
                step_data.errors.append(data['error'])

        print(f"    Capturadas {len(step_data.times)} muestras")
        return step_data

    def run_test(self, setpoints: List[float], step_duration: float = 3.0):
        """Ejecuta test con múltiples escalones"""
        print("\n" + "="*60)
        print("TEST DE RESPUESTA A ESCALONES")
        print("="*60)
        print(f"Escalones: {setpoints}")
        print(f"Duración por escalón: {step_duration}s")

        # Habilitar motor y control
        self.send_cmd("EM:1")
        self.send_cmd("EF:1")
        self.send_cmd("EP:1")
        self.send_cmd("SS:1")
        time.sleep(0.5)
        self.ser.reset_input_buffer()

        self.data = []

        for i, sp in enumerate(setpoints):
            print(f"\n[{i+1}/{len(setpoints)}]", end="")
            step_data = self.capture_step(sp, step_duration)
            self.data.append(step_data)

        # Detener
        self.send_cmd("S:0")
        self.send_cmd("SS:0")
        self.send_cmd("EM:0")

        print("\n" + "="*60)
        print("Captura completada!")

    def analyze_steps(self):
        """Analiza cada escalón"""
        print("\n" + "="*60)
        print("ANÁLISIS DE RESPUESTA")
        print("="*60)

        prev_setpoint = 0

        for i, step in enumerate(self.data):
            if len(step.times) < 10:
                prev_setpoint = step.setpoint
                continue

            vel = np.array(step.velocities)
            sp = step.setpoint

            if sp == 0:
                prev_setpoint = sp
                continue

            # Valor final (promedio último 20%)
            final_idx = int(len(vel) * 0.8)
            vel_final = np.mean(vel[final_idx:])

            # Valor inicial (primeras muestras)
            vel_initial = vel[0] if len(vel) > 0 else prev_setpoint

            # Determinar si es escalón ascendente o descendente
            is_ascending = sp > vel_initial

            # Overshoot/Undershoot
            if is_ascending:
                # Escalón ascendente: overshoot es ir por encima del setpoint
                vel_max = np.max(vel)
                overshoot = max(0, (vel_max - sp) / sp * 100) if sp != 0 else 0
                overshoot_type = "Overshoot"
            else:
                # Escalón descendente: undershoot es ir por debajo del setpoint
                vel_min = np.min(vel)
                overshoot = max(0, (sp - vel_min) / sp * 100) if sp != 0 else 0
                overshoot_type = "Undershoot"

            # Error en estado estable
            ss_error = abs(sp - vel_final)
            ss_error_pct = (ss_error / abs(sp) * 100) if sp != 0 else 0

            # Settling time (2% banda) - buscar desde el final hacia atrás
            tolerance = abs(sp) * 0.02
            settled = np.abs(vel - sp) < tolerance
            settling_time = step.times[-1]  # Default: nunca se estableció

            for j in range(len(settled)-1, -1, -1):
                if not settled[j]:
                    if j < len(step.times) - 1:
                        settling_time = step.times[j]
                    break
            else:
                settling_time = step.times[0]

            # Rise/Fall time (10% a 90% del cambio)
            if is_ascending:
                target_10 = vel_initial + (sp - vel_initial) * 0.1
                target_90 = vel_initial + (sp - vel_initial) * 0.9
                idx_10 = np.where(vel >= target_10)[0]
                idx_90 = np.where(vel >= target_90)[0]
            else:
                target_10 = vel_initial - (vel_initial - sp) * 0.1
                target_90 = vel_initial - (vel_initial - sp) * 0.9
                idx_10 = np.where(vel <= target_10)[0]
                idx_90 = np.where(vel <= target_90)[0]

            rise_time = 0
            if len(idx_10) > 0 and len(idx_90) > 0:
                rise_time = step.times[idx_90[0]] - step.times[idx_10[0]]

            direction = "↑" if is_ascending else "↓"
            print(f"\nEscalón {i+1}: {prev_setpoint:.0f} → {sp:.0f} mm/s {direction}")
            print(f"  {overshoot_type}:   {overshoot:.1f}%")
            print(f"  Rise/Fall time: {rise_time:.3f}s")
            print(f"  Settling time:  {settling_time:.3f}s")
            print(f"  Error SS:       {ss_error:.2f} mm/s ({ss_error_pct:.2f}%)")
            print(f"  Vel final:      {vel_final:.2f} mm/s")

            prev_setpoint = sp

    def plot_results(self, save_path: Optional[str] = None):
        """Genera gráficos de los resultados"""
        if not self.data:
            print("No hay datos para graficar")
            return

        # Concatenar todos los datos con tiempo continuo
        all_times = []
        all_velocities = []
        all_setpoints = []
        all_voltages = []
        all_errors = []

        time_offset = 0
        step_markers = []  # Para marcar cambios de escalón

        for step in self.data:
            if len(step.times) == 0:
                continue

            step_markers.append(time_offset)

            for i, t in enumerate(step.times):
                all_times.append(t + time_offset)
                all_velocities.append(step.velocities[i])
                all_setpoints.append(step.setpoint)
                all_voltages.append(step.voltages[i])
                all_errors.append(step.errors[i])

            time_offset = all_times[-1] if all_times else 0

        # Crear figura
        fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)

        # Gráfico 1: Velocidad vs Setpoint
        ax1 = axes[0]
        ax1.plot(all_times, all_velocities, 'b-', linewidth=1.5, label='Velocidad real')
        ax1.plot(all_times, all_setpoints, 'r--', linewidth=2, label='Setpoint')

        # Marcar cambios de escalón
        for t in step_markers[1:]:
            ax1.axvline(x=t, color='gray', linestyle=':', alpha=0.5)

        # Banda de 2% alrededor del setpoint
        sp_array = np.array(all_setpoints)
        ax1.fill_between(all_times, sp_array * 0.98, sp_array * 1.02,
                         alpha=0.2, color='green', label='Banda ±2%')

        ax1.set_ylabel('Velocidad (mm/s)', fontsize=12)
        ax1.set_title('Respuesta a Escalones de Velocidad', fontsize=14)
        ax1.legend(loc='upper right')
        ax1.grid(True, alpha=0.3)

        # Gráfico 2: Voltaje
        ax2 = axes[1]
        ax2.plot(all_times, all_voltages, 'g-', linewidth=1.5)
        for t in step_markers[1:]:
            ax2.axvline(x=t, color='gray', linestyle=':', alpha=0.5)
        ax2.set_ylabel('Voltaje (V)', fontsize=12)
        ax2.set_title('Señal de Control', fontsize=14)
        ax2.grid(True, alpha=0.3)

        # Gráfico 3: Error
        ax3 = axes[2]
        ax3.plot(all_times, all_errors, 'm-', linewidth=1.5)
        ax3.axhline(y=0, color='k', linestyle='-', alpha=0.3)
        for t in step_markers[1:]:
            ax3.axvline(x=t, color='gray', linestyle=':', alpha=0.5)
        ax3.set_xlabel('Tiempo (s)', fontsize=12)
        ax3.set_ylabel('Error (mm/s)', fontsize=12)
        ax3.set_title('Error de Seguimiento', fontsize=14)
        ax3.grid(True, alpha=0.3)

        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=150)
            print(f"\nGráfico guardado en: {save_path}")

        plt.show()

    def save_data(self, filepath: str):
        """Guarda datos en JSON"""
        data_dict = {
            'steps': [
                {
                    'setpoint': s.setpoint,
                    'times': s.times,
                    'velocities': s.velocities,
                    'voltages': s.voltages,
                    'errors': s.errors
                }
                for s in self.data
            ]
        }
        with open(filepath, 'w') as f:
            json.dump(data_dict, f, indent=2)
        print(f"Datos guardados en: {filepath}")


def main():
    parser = argparse.ArgumentParser(description='Test de respuesta a escalones')
    parser.add_argument('--port', '-p', type=str, required=True,
                        help='Puerto serial (ej: COM12)')
    parser.add_argument('--steps', '-s', type=str, default='0,200,400,300,500,200,0',
                        help='Setpoints separados por coma (default: 0,200,400,300,500,200,0)')
    parser.add_argument('--duration', '-d', type=float, default=3.0,
                        help='Duración por escalón en segundos (default: 3.0)')
    parser.add_argument('--output', '-o', type=str, default='step_response_data.json',
                        help='Archivo de salida')

    args = parser.parse_args()

    # Parsear setpoints
    setpoints = [float(x.strip()) for x in args.steps.split(',')]

    capture = StepResponseCapture(args.port)

    if not capture.connect():
        return

    try:
        capture.run_test(setpoints, args.duration)
        capture.analyze_steps()
        capture.save_data(args.output)
        capture.plot_results(args.output.replace('.json', '_plot.png'))

    except KeyboardInterrupt:
        print("\n\nTest cancelado")
    finally:
        capture.disconnect()


if __name__ == "__main__":
    main()
