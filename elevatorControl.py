import RPi.GPIO as GPIO
import time
import sys
import termios
import tty
import threading
import queue
from datetime import datetime

# GPIO setup
GPIO.setmode(GPIO.BCM)
FLOOR_LEDS = [4, 17, 27, 10, 18]
DOOR_OPEN_LED = 23
DOOR_CLOSE_LED = 24
MOTOR_PIN = 25
SEGMENTS = [13, 6, 12, 21, 16, 19, 26]
DIGIT_MAP = {
    0: [1,1,1,1,1,1,0],
    1: [0,1,1,0,0,0,0],
    2: [1,1,0,1,1,0,1],
    3: [1,1,1,1,0,0,1],
    4: [0,1,1,0,0,1,1],
}
DOOR_BUTTON_PIN = 5

# initialize GPIO pins
gpio_pins = FLOOR_LEDS + [DOOR_OPEN_LED, DOOR_CLOSE_LED, MOTOR_PIN] + SEGMENTS
GPIO.setup(DOOR_BUTTON_PIN, GPIO.IN, pull_up_down=GPIO.PUD_UP)
for pin in gpio_pins:
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)

# global state
target_floor = 0
current_floor = 0
door_open = False
motor_running = False
motor_direction = None
exit_flag = False
floor_queue = queue.Queue()

# timestamp helper
def timestamp():
    return datetime.now().strftime("%Y-%m-%d %H:%M:%S")

# display helpers
def display_floor(floor):
    pattern = DIGIT_MAP.get(floor, [0]*7)
    for pin, bit in zip(SEGMENTS, pattern):
        GPIO.output(pin, GPIO.HIGH if bit else GPIO.LOW)

def update_floor_leds():
    for idx, pin in enumerate(FLOOR_LEDS):
        GPIO.output(pin, GPIO.HIGH if idx == current_floor else GPIO.LOW)

# hardware actions
def close_doors():
    global door_open
    if door_open:
        GPIO.output(DOOR_OPEN_LED, GPIO.LOW)
        GPIO.output(DOOR_CLOSE_LED, GPIO.HIGH)
        time.sleep(0.5)
        GPIO.output(DOOR_CLOSE_LED, GPIO.LOW)
        door_open = False
        update_floor_leds()
        display_floor(current_floor)
        print(f"{timestamp()} - Doors closed")


def open_doors():
    global door_open
    if not door_open:
        GPIO.output(DOOR_CLOSE_LED, GPIO.LOW)
        GPIO.output(DOOR_OPEN_LED, GPIO.HIGH)
        door_open = True
        update_floor_leds()
        display_floor(current_floor)
        print(f"{timestamp()} - Doors opened")


def start_motor(up=True):
    global motor_running, motor_direction
    GPIO.output(MOTOR_PIN, GPIO.HIGH)
    motor_running = True
    motor_direction = 'up' if up else 'down'
    print(f"{timestamp()} - Motor {'↑' if up else '↓'}")


def stop_motor():
    global motor_running, motor_direction
    GPIO.output(MOTOR_PIN, GPIO.LOW)
    motor_running = False
    motor_direction = None
    print(f"{timestamp()} - Motor stopped")


def move_one_floor():
    global current_floor
    time.sleep(2)
    if motor_direction == 'up' and current_floor < len(FLOOR_LEDS)-1:
        current_floor += 1
    elif motor_direction == 'down' and current_floor > 0:
        current_floor -= 1
    update_floor_leds()
    display_floor(current_floor)
    print(f"{timestamp()} - Arrived at floor {current_floor}")

# keyboard input
def getch():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def input_listener():
    global exit_flag
    while not exit_flag:
        c = getch()
        if c == 'q':
            exit_flag = True
            print(f"{timestamp()} - Exit requested")
        elif c in '01234':
            floor_queue.put(int(c))
            print(f"{timestamp()} - Queued floor {c}")

# BDD state machine using original control_memory & table
class ControlMemory:
    def __init__(self, control=None, imm_transition=False):
        self.control = control
        self.imm_transition = imm_transition

class BDDEntry:
    def __init__(self, n_type, n_index, successor0, successor1, bdd_func):
        self.N_type = n_type
        self.N_index = n_index
        self.successor0 = successor0
        self.successor1 = successor1
        self.bdd_func = bdd_func

class SLCStateMachineDriver:
    def __init__(self, bdd_table, control_mem):
        self.BDD_Table = bdd_table
        self.control_memory = control_mem

    def execute(self, cmem, index, tf, x):
        global current_floor
        vec = cmem[index].control
        if vec[0]:
            close_doors(); time.sleep(3); x[2] = 1
        elif vec[1]:
            open_doors(); time.sleep(3)
        if vec[2]:
            time.sleep(2)
        elif vec[3]:
            time.sleep(1)
            change = 1 if x[4] else -1
            while not x[3]:
                start_motor(tf>current_floor)
                move_one_floor()
                stop_motor()
                x[3] = int(current_floor == tf)

    def run(self, tf):
        global x
        x = [0, 1, 0, int(current_floor==tf), int(tf>current_floor)]
        i = 0
        while True:
            entry = self.BDD_Table[i]
            idx = entry.N_index
            if entry.N_type == 'x':
                i = entry.successor1 if x[idx] else entry.successor0
            else:
                if self.control_memory[idx].control is not None:
                    self.execute(self.control_memory, idx, tf, x)
                i = entry.successor1
                if idx == 6:
                    break

# original control vectors & BDD table
control_memory = {
    0: ControlMemory(None, False),
    1: ControlMemory([1, 0, 0, 0], False),
    2: ControlMemory(None, True),
    3: ControlMemory(None, True),
    4: ControlMemory([0, 0, 0, 1], False),
    5: ControlMemory([0, 0, 1, 0], True),
    6: ControlMemory([0, 1, 0, 0], True)
}
BDD_Table = {
    0: BDDEntry('x', 1, 1, 2, 'F_a0'),
    1: BDDEntry('a', 0, None, 0, 'F_a0'),
    2: BDDEntry('a', 1, None, 3, 'F_a0'),
    3: BDDEntry('x', 2, 6, 4, 'F_a1'),
    4: BDDEntry('x', 3, 5, 9, 'F_a1'),
    5: BDDEntry('x', 4, 7, 8, 'F_a1'),
    6: BDDEntry('a', 1, None, 3, 'F_a1'),
    7: BDDEntry('a', 2, None, 10, 'F_a1'),
    8: BDDEntry('a', 3, None, 11, 'F_a1'),
    9: BDDEntry('a', 6, None, 16, 'F_a1'),
    10: BDDEntry('a', 4, None, 12, 'F_a2'),
    11: BDDEntry('a', 4, None, 12, 'F_a3'),
    12: BDDEntry('x', 3, 13, 14, 'F_a4'),
    13: BDDEntry('a', 4, None, 12, 'F_a4'),
    14: BDDEntry('a', 5, None, 15, 'F_a4'),
    15: BDDEntry('a', 6, None, 16, 'F_a5'),
    16: BDDEntry('a', 0, None, 0, 'F_a6')
}

# main loop
def initialize():
    global current_floor, door_open
    current_floor = 0
    door_open = True
    close_doors()
    update_floor_leds()
    display_floor(0)
    print(f"{timestamp()} - Initialized. Press q to quit.")

def main():
    global exit_flag
    initialize()
    threading.Thread(target=input_listener, daemon=True).start()
    driver = SLCStateMachineDriver(BDD_Table, control_memory)
    while not exit_flag:
        if not floor_queue.empty() and not motor_running:
            tf = floor_queue.get()
            print(f"{timestamp()} - Request: {tf}")
            driver.run(tf)
            print(f"{timestamp()} - Arrived at {current_floor}")
        time.sleep(1)
    GPIO.cleanup()

if __name__ == '__main__':
    main()