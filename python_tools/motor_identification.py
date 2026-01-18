#!/usr/bin/env python3
"""
Motor System Identification Script
===================================
Este script identifica la relacion velocidad-voltaje del motor
para crear el modelo feedforward: V = a * velocidad + b

Uso:
    python motor_identification.py --port COM3

Proceso:
    1. Aplica diferentes voltajes al motor
    2. Mide la velocidad estable a cada voltaje
    3. Ajusta un modelo lineal (regresion)
    4. Genera graficos y coeficientes
"""

import serial
import time
import argparse
import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass
from typing import List, Tuple, Optional
import json
import os

@dataclass
class DataPoint:
    """Punto de datos: voltaje aplicado y velocidad medida"""
    voltage: float
    velocity: float
    velocity_std: float  # Desviacion estandar

class MotorSerial:
    """Clase para comunicacion serial con el STM32"""

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None

    def connect(self) -> bool:
        """Conectar al puerto serial"""
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=self.timeout
            )
            time.sleep(2)  # Esperar reset del STM32
            self.ser.reset_input_buffer()
            print(f"Conectado a {self.port}")

            # Leer mensaje de bienvenida
            response = self.read_line()
            if response:
                print(f"STM32: {response}")
            return True
        except serial.SerialException as e:
            print(f"Error conectando: {e}")
            return False

    def disconnect(self):
        """Desconectar"""
        if self.ser and self.ser.is_open:
            self.send_command("EM:0")  # Deshabilitar motor
            self.ser.close()
            print("Desconectado")

    def send_command(self, cmd: str) -> str:
        """Enviar comando y recibir respuesta"""
        if not self.ser or not self.ser.is_open:
            return ""

        self.ser.write(f"{cmd}\r\n".encode())
        time.sleep(0.05)
        return self.read_line()

    def read_line(self) -> str:
        """Leer una linea del serial"""
        if not self.ser:
            return ""
        try:
            line = self.ser.readline().decode().strip()
            return line
        except:
            return ""

    def enable_motor(self) -> bool:
        """Habilitar el motor"""
        response = self.send_command("EM:1")
        return "OK" in response

    def disable_motor(self):
        """Deshabilitar el motor"""
        self.send_command("EM:0")

    def set_voltage(self, voltage: float) -> bool:
        """Establecer voltaje directo"""
        response = self.send_command(f"V:{voltage:.3f}")
        return "OK" in response

    def set_pwm(self, pwm: int) -> bool:
        """Establecer PWM directo"""
        response = self.send_command(f"P:{pwm}")
        return "OK" in response

    def get_status(self) -> dict:
        """Obtener estado actual del motor"""
        response = self.send_command("ST")
        if not response.startswith("STATUS:"):
            return {}

        # Parsear: STATUS:VEL=x,SET=x,VOLT=x,...
        data = {}
        parts = response[7:].split(",")
        for part in parts:
            if "=" in part:
                key, value = part.split("=")
                try:
                    data[key] = float(value)
                except ValueError:
                    data[key] = value
        return data

    def start_streaming(self):
        """Iniciar streaming de datos"""
        self.send_command("SS:1")

    def stop_streaming(self):
        """Detener streaming"""
        self.send_command("SS:0")

    def read_telemetry(self) -> Optional[dict]:
        """Leer un paquete de telemetria"""
        line = self.read_line()
        if not line.startswith("T:"):
            return None

        # Formato: T:timestamp,velocity,setpoint,voltage,pwm,error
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


class MotorIdentifier:
    """Identificador del sistema motor"""

    def __init__(self, motor: MotorSerial):
        self.motor = motor
        self.data_points: List[DataPoint] = []

        # Parametros de identificacion
        self.voltage_min = 0.5    # Voltaje minimo para probar
        self.voltage_max = 6.0    # Voltaje maximo para probar
        self.voltage_steps = 12   # Numero de pasos
        self.settle_time = 2.0    # Tiempo de estabilizacion (s)
        self.sample_time = 2.0    # Tiempo de muestreo (s)
        self.sample_rate = 100    # Hz (10ms por muestra)

        # Resultados
        self.a = 0.0  # Coeficiente lineal
        self.b = 0.0  # Offset
        self.r_squared = 0.0

    def identify(self, verbose: bool = True) -> bool:
        """
        Ejecutar identificacion del sistema

        Returns:
            True si la identificacion fue exitosa
        """
        print("\n" + "="*60)
        print("IDENTIFICACION DEL SISTEMA MOTOR")
        print("="*60)

        # Generar voltajes a probar
        voltages = np.linspace(self.voltage_min, self.voltage_max, self.voltage_steps)

        # Habilitar motor
        if not self.motor.enable_motor():
            print("ERROR: No se pudo habilitar el motor")
            return False

        print(f"\nProbando {len(voltages)} voltajes de {self.voltage_min}V a {self.voltage_max}V")
        print("-" * 60)

        self.data_points = []

        try:
            for i, voltage in enumerate(voltages):
                if verbose:
                    print(f"\n[{i+1}/{len(voltages)}] Aplicando V = {voltage:.2f}V...")

                # Aplicar voltaje
                self.motor.set_voltage(voltage)

                # Esperar estabilizacion
                time.sleep(self.settle_time)

                # Recolectar muestras
                velocities = []
                self.motor.start_streaming()

                start_time = time.time()
                while time.time() - start_time < self.sample_time:
                    data = self.motor.read_telemetry()
                    if data and 'velocity' in data:
                        velocities.append(data['velocity'])

                self.motor.stop_streaming()

                if len(velocities) > 10:
                    vel_mean = np.mean(velocities)
                    vel_std = np.std(velocities)

                    self.data_points.append(DataPoint(
                        voltage=voltage,
                        velocity=vel_mean,
                        velocity_std=vel_std
                    ))

                    if verbose:
                        print(f"   Velocidad: {vel_mean:.2f} +/- {vel_std:.2f} mm/s ({len(velocities)} muestras)")
                else:
                    print(f"   ADVERTENCIA: Pocas muestras ({len(velocities)})")

            # Parar motor
            self.motor.set_voltage(0)
            self.motor.disable_motor()

            # Ajustar modelo
            return self._fit_model()

        except KeyboardInterrupt:
            print("\n\nIdentificacion cancelada por usuario")
            self.motor.set_voltage(0)
            self.motor.disable_motor()
            return False

    def _fit_model(self) -> bool:
        """Ajustar modelo lineal V = a * vel + b"""
        if len(self.data_points) < 3:
            print("ERROR: Insuficientes puntos de datos")
            return False

        # Extraer datos
        velocities = np.array([dp.velocity for dp in self.data_points])
        voltages = np.array([dp.voltage for dp in self.data_points])

        # Filtrar puntos donde el motor no se movio
        mask = velocities > 5.0  # Minimo 5 mm/s
        if np.sum(mask) < 3:
            print("ERROR: El motor no se movio suficiente")
            return False

        vel_filtered = velocities[mask]
        volt_filtered = voltages[mask]

        # Regresion lineal: voltage = a * velocity + b
        # Pero queremos velocity -> voltage, asi que:
        # velocity = m * voltage + c  =>  voltage = (1/m) * velocity - (c/m)

        # Ajuste: vel = m * volt + c
        coeffs = np.polyfit(volt_filtered, vel_filtered, 1)
        m = coeffs[0]  # pendiente vel/volt
        c = coeffs[1]  # offset

        # Invertir: volt = (1/m) * vel - (c/m)
        if abs(m) > 0.001:
            self.a = 1.0 / m
            self.b = -c / m
        else:
            print("ERROR: Pendiente demasiado pequena")
            return False

        # Calcular R^2
        vel_predicted = m * volt_filtered + c
        ss_res = np.sum((vel_filtered - vel_predicted) ** 2)
        ss_tot = np.sum((vel_filtered - np.mean(vel_filtered)) ** 2)
        self.r_squared = 1 - (ss_res / ss_tot) if ss_tot > 0 else 0

        print("\n" + "="*60)
        print("RESULTADOS DE IDENTIFICACION")
        print("="*60)
        print(f"\nModelo: V = {self.a:.6f} * velocidad + {self.b:.4f}")
        print(f"R^2 = {self.r_squared:.4f}")
        print(f"\nPara aplicar en STM32:")
        print(f"   FA:{self.a:.6f}")
        print(f"   FB:{self.b:.4f}")
        print(f"   FI:1")

        return True

    def plot_results(self, save_path: Optional[str] = None):
        """Generar graficos de los resultados"""
        if len(self.data_points) < 2:
            print("No hay datos para graficar")
            return

        velocities = np.array([dp.velocity for dp in self.data_points])
        voltages = np.array([dp.voltage for dp in self.data_points])
        vel_stds = np.array([dp.velocity_std for dp in self.data_points])

        fig, axes = plt.subplots(1, 2, figsize=(14, 5))

        # Grafico 1: Voltaje vs Velocidad con ajuste
        ax1 = axes[0]
        ax1.errorbar(voltages, velocities, yerr=vel_stds,
                     fmt='bo', capsize=5, label='Datos medidos')

        # Linea de ajuste
        volt_line = np.linspace(0, self.voltage_max, 100)
        vel_line = (volt_line - self.b) / self.a if self.a != 0 else volt_line * 0
        ax1.plot(volt_line, vel_line, 'r-', linewidth=2,
                 label=f'Ajuste: vel = {1/self.a:.2f}*V + {-self.b/self.a:.2f}')

        ax1.set_xlabel('Voltaje (V)', fontsize=12)
        ax1.set_ylabel('Velocidad (mm/s)', fontsize=12)
        ax1.set_title('Caracteristica Voltaje-Velocidad', fontsize=14)
        ax1.legend()
        ax1.grid(True, alpha=0.3)

        # Grafico 2: Velocidad vs Voltaje (modelo feedforward)
        ax2 = axes[1]
        ax2.plot(velocities, voltages, 'go', markersize=8, label='Datos medidos')

        # Linea de ajuste del feedforward
        vel_ff = np.linspace(0, max(velocities), 100)
        volt_ff = self.a * vel_ff + self.b
        ax2.plot(vel_ff, volt_ff, 'r-', linewidth=2,
                 label=f'FF: V = {self.a:.4f}*vel + {self.b:.2f}')

        ax2.set_xlabel('Velocidad (mm/s)', fontsize=12)
        ax2.set_ylabel('Voltaje (V)', fontsize=12)
        ax2.set_title('Modelo Feedforward', fontsize=14)
        ax2.legend()
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=150)
            print(f"\nGrafico guardado en: {save_path}")

        plt.show()

    def save_results(self, filepath: str):
        """Guardar resultados en archivo JSON"""
        results = {
            'feedforward': {
                'a': self.a,
                'b': self.b,
                'r_squared': self.r_squared
            },
            'data_points': [
                {
                    'voltage': dp.voltage,
                    'velocity': dp.velocity,
                    'velocity_std': dp.velocity_std
                }
                for dp in self.data_points
            ],
            'parameters': {
                'voltage_min': self.voltage_min,
                'voltage_max': self.voltage_max,
                'voltage_steps': self.voltage_steps,
                'settle_time': self.settle_time,
                'sample_time': self.sample_time
            }
        }

        with open(filepath, 'w') as f:
            json.dump(results, f, indent=2)

        print(f"Resultados guardados en: {filepath}")

    def apply_to_stm32(self) -> bool:
        """Enviar coeficientes identificados al STM32"""
        print("\nAplicando coeficientes al STM32...")

        r1 = self.motor.send_command(f"FA:{self.a:.6f}")
        r2 = self.motor.send_command(f"FB:{self.b:.4f}")
        r3 = self.motor.send_command("FI:1")  # Marcar como identificado

        if "OK" in r1 and "OK" in r2 and "OK" in r3:
            print("Coeficientes aplicados exitosamente!")
            return True
        else:
            print("Error aplicando coeficientes")
            return False


def main():
    parser = argparse.ArgumentParser(description='Identificacion del sistema motor')
    parser.add_argument('--port', '-p', type=str, required=True,
                        help='Puerto serial (ej: COM3, /dev/ttyUSB0)')
    parser.add_argument('--vmin', type=float, default=0.5,
                        help='Voltaje minimo (default: 0.5)')
    parser.add_argument('--vmax', type=float, default=6.0,
                        help='Voltaje maximo (default: 6.0)')
    parser.add_argument('--steps', type=int, default=12,
                        help='Numero de pasos de voltaje (default: 12)')
    parser.add_argument('--settle', type=float, default=2.0,
                        help='Tiempo de estabilizacion en segundos (default: 2.0)')
    parser.add_argument('--sample', type=float, default=2.0,
                        help='Tiempo de muestreo en segundos (default: 2.0)')
    parser.add_argument('--output', '-o', type=str, default='identification_results.json',
                        help='Archivo de salida JSON')
    parser.add_argument('--apply', '-a', action='store_true',
                        help='Aplicar coeficientes al STM32 automaticamente')

    args = parser.parse_args()

    # Crear conexion serial
    motor = MotorSerial(args.port)

    if not motor.connect():
        return

    try:
        # Crear identificador
        identifier = MotorIdentifier(motor)
        identifier.voltage_min = args.vmin
        identifier.voltage_max = args.vmax
        identifier.voltage_steps = args.steps
        identifier.settle_time = args.settle
        identifier.sample_time = args.sample

        # Ejecutar identificacion
        if identifier.identify():
            # Guardar resultados
            identifier.save_results(args.output)

            # Graficar
            plot_path = args.output.replace('.json', '_plot.png')
            identifier.plot_results(plot_path)

            # Aplicar al STM32 si se solicita
            if args.apply:
                identifier.apply_to_stm32()

    finally:
        motor.disconnect()


if __name__ == "__main__":
    main()
