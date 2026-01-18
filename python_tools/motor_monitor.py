#!/usr/bin/env python3
"""
Motor Real-Time Monitor
========================
Herramienta interactiva para:
- Monitorear velocidad en tiempo real
- Enviar comandos manualmente
- Graficar respuestas en vivo
- Probar diferentes setpoints

Uso:
    python motor_monitor.py --port COM3
"""

import serial
import time
import argparse
import threading
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
from typing import Optional
import sys

class MotorMonitor:
    """Monitor en tiempo real del motor"""

    def __init__(self, port: str, buffer_size: int = 500):
        self.port = port
        self.ser: Optional[serial.Serial] = None
        self.running = False

        # Buffers circulares para datos
        self.buffer_size = buffer_size
        self.times = deque(maxlen=buffer_size)
        self.velocities = deque(maxlen=buffer_size)
        self.setpoints = deque(maxlen=buffer_size)
        self.voltages = deque(maxlen=buffer_size)
        self.errors = deque(maxlen=buffer_size)

        self.start_time = 0
        self.lock = threading.Lock()

    def connect(self) -> bool:
        """Conectar al puerto serial"""
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=115200,
                timeout=0.1
            )
            time.sleep(2)
            self.ser.reset_input_buffer()
            print(f"Conectado a {self.port}")

            # Leer mensaje de bienvenida
            line = self.ser.readline().decode().strip()
            if line:
                print(f"STM32: {line}")

            return True
        except serial.SerialException as e:
            print(f"Error: {e}")
            return False

    def disconnect(self):
        """Desconectar"""
        self.running = False
        if self.ser and self.ser.is_open:
            self.send_command("SS:0")
            self.send_command("EM:0")
            self.ser.close()
            print("Desconectado")

    def send_command(self, cmd: str) -> str:
        """Enviar comando"""
        if not self.ser:
            return ""
        self.ser.write(f"{cmd}\r\n".encode())
        time.sleep(0.02)
        try:
            return self.ser.readline().decode().strip()
        except:
            return ""

    def read_thread(self):
        """Thread de lectura de datos"""
        while self.running:
            try:
                if self.ser and self.ser.in_waiting:
                    line = self.ser.readline().decode().strip()

                    if line.startswith("T:"):
                        parts = line[2:].split(",")
                        if len(parts) >= 6:
                            with self.lock:
                                t = time.time() - self.start_time
                                self.times.append(t)
                                self.velocities.append(float(parts[1]))
                                self.setpoints.append(float(parts[2]))
                                self.voltages.append(float(parts[3]))
                                self.errors.append(float(parts[5]))
            except:
                pass
            time.sleep(0.001)

    def start_monitoring(self):
        """Iniciar monitoreo"""
        self.running = True
        self.start_time = time.time()

        # Iniciar streaming
        self.send_command("SS:1")

        # Iniciar thread de lectura
        self.read_thread_handle = threading.Thread(target=self.read_thread, daemon=True)
        self.read_thread_handle.start()

    def stop_monitoring(self):
        """Detener monitoreo"""
        self.running = False
        self.send_command("SS:0")

    def plot_live(self):
        """Grafico en vivo con matplotlib"""
        fig, axes = plt.subplots(3, 1, figsize=(12, 8))

        # Configurar ejes
        ax1, ax2, ax3 = axes

        line_vel, = ax1.plot([], [], 'b-', label='Velocidad', linewidth=1.5)
        line_sp, = ax1.plot([], [], 'r--', label='Setpoint', linewidth=1.5)
        ax1.set_ylabel('Velocidad (mm/s)')
        ax1.set_title('Monitor de Motor en Tiempo Real')
        ax1.legend(loc='upper right')
        ax1.grid(True, alpha=0.3)

        line_volt, = ax2.plot([], [], 'g-', label='Voltaje', linewidth=1.5)
        ax2.set_ylabel('Voltaje (V)')
        ax2.legend(loc='upper right')
        ax2.grid(True, alpha=0.3)

        line_err, = ax3.plot([], [], 'm-', label='Error', linewidth=1.5)
        ax3.set_xlabel('Tiempo (s)')
        ax3.set_ylabel('Error (mm/s)')
        ax3.legend(loc='upper right')
        ax3.grid(True, alpha=0.3)

        def init():
            for ax in axes:
                ax.set_xlim(0, 10)
            ax1.set_ylim(-50, 200)
            ax2.set_ylim(0, 7)
            ax3.set_ylim(-50, 50)
            return line_vel, line_sp, line_volt, line_err

        def update(frame):
            with self.lock:
                if len(self.times) > 1:
                    t = list(self.times)
                    v = list(self.velocities)
                    sp = list(self.setpoints)
                    volt = list(self.voltages)
                    err = list(self.errors)

                    line_vel.set_data(t, v)
                    line_sp.set_data(t, sp)
                    line_volt.set_data(t, volt)
                    line_err.set_data(t, err)

                    # Ajustar ejes X
                    if t[-1] > 10:
                        for ax in axes:
                            ax.set_xlim(t[-1] - 10, t[-1])

                    # Ajustar eje Y de velocidad
                    if v:
                        v_max = max(max(v), max(sp)) * 1.2 if sp else max(v) * 1.2
                        v_min = min(min(v), 0)
                        ax1.set_ylim(v_min - 10, v_max + 10)

            return line_vel, line_sp, line_volt, line_err

        ani = FuncAnimation(fig, update, init_func=init,
                           interval=50, blit=True, cache_frame_data=False)

        plt.tight_layout()
        plt.show()

    def interactive_console(self):
        """Consola interactiva para enviar comandos"""
        print("\n" + "="*60)
        print("CONSOLA INTERACTIVA - Comandos disponibles:")
        print("="*60)
        print("  v <valor>   - Establecer voltaje (ej: v 3.5)")
        print("  s <valor>   - Establecer velocidad (ej: s 100)")
        print("  p <valor>   - Establecer PWM (ej: p 1000)")
        print("  kp <valor>  - Establecer Kp")
        print("  ki <valor>  - Establecer Ki")
        print("  kd <valor>  - Establecer Kd")
        print("  em <0/1>    - Habilitar/deshabilitar motor")
        print("  ep <0/1>    - Habilitar/deshabilitar PID")
        print("  st          - Obtener estado")
        print("  plot        - Abrir grafico en vivo")
        print("  q           - Salir")
        print("-"*60)

        while True:
            try:
                cmd = input("\n> ").strip().lower()

                if not cmd:
                    continue

                if cmd == 'q' or cmd == 'quit':
                    break

                elif cmd == 'plot':
                    print("Abriendo grafico... (cierra la ventana para continuar)")
                    self.plot_live()

                elif cmd == 'st':
                    response = self.send_command("ST")
                    print(f"Estado: {response}")

                elif cmd.startswith('v '):
                    val = float(cmd[2:])
                    response = self.send_command(f"V:{val}")
                    print(response)

                elif cmd.startswith('s '):
                    val = float(cmd[2:])
                    response = self.send_command(f"S:{val}")
                    print(response)

                elif cmd.startswith('p '):
                    val = int(cmd[2:])
                    response = self.send_command(f"P:{val}")
                    print(response)

                elif cmd.startswith('kp '):
                    val = float(cmd[3:])
                    response = self.send_command(f"KP:{val}")
                    print(response)

                elif cmd.startswith('ki '):
                    val = float(cmd[3:])
                    response = self.send_command(f"KI:{val}")
                    print(response)

                elif cmd.startswith('kd '):
                    val = float(cmd[3:])
                    response = self.send_command(f"KD:{val}")
                    print(response)

                elif cmd.startswith('em '):
                    val = cmd[3:]
                    response = self.send_command(f"EM:{val}")
                    print(response)

                elif cmd.startswith('ep '):
                    val = cmd[3:]
                    response = self.send_command(f"EP:{val}")
                    print(response)

                else:
                    # Enviar comando directo
                    response = self.send_command(cmd.upper())
                    print(response if response else "(sin respuesta)")

            except ValueError as e:
                print(f"Error de formato: {e}")
            except KeyboardInterrupt:
                break

        print("\nSaliendo...")


def main():
    parser = argparse.ArgumentParser(description='Motor Monitor')
    parser.add_argument('--port', '-p', type=str, required=True,
                        help='Puerto serial')
    parser.add_argument('--plot', action='store_true',
                        help='Iniciar directamente con grafico')

    args = parser.parse_args()

    monitor = MotorMonitor(args.port)

    if not monitor.connect():
        return

    try:
        monitor.start_monitoring()

        if args.plot:
            monitor.plot_live()
        else:
            monitor.interactive_console()

    finally:
        monitor.stop_monitoring()
        monitor.disconnect()


if __name__ == "__main__":
    main()
