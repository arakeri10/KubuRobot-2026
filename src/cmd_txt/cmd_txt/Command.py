from enum import Enum, auto


class ComType(Enum):
    NONE = 0
    MOTOR = auto()
    SENSOR = auto()
    ACTION = auto()
    DYNAMIXEL = auto()
    ALL = auto()
    PREDICT_PATH = auto()

    def __int__(self):
        return self.value


class Type(Enum):
    # General commands
    RASP_LINK = 0
    CMD_DEBUG = auto()
    CMD_RESET = auto()
    CMD_STOP = auto()
    START = auto()

    # Specific commands

    # STM Motor commands
    MOVE = auto()
    PID = auto()
    MOTOR = auto()
    UP_POS = auto()
    UNLOCK_WHEELS = auto()

    # STM Sensor commands
    NEMA = auto()

    # STM Pump commands
    PUMP = auto()
    RELEASE = auto()

    # DYNAMIXEL commands
    ROUTINE = auto()

    # LIDAR commands
    LIDAR = auto()

    # Other commands
    TIRETTE = auto()

    # IHM
    ZONE_COLOR = auto()
    STARTING_SIDE = auto()

    # Other
    NONE = auto()

    DELAY = auto()

    PATH_REQUEST = auto()

    def __int__(self):
        return self.value


class SubType(Enum):
    # Specific subtypes

    # STM Motor subtypes
    COORDINATE_MOVE = 0
    ORIENTATION_MOVE = auto()
    PID_DISTANCE = auto()
    PID_ANGLE = auto()
    ODOMETER = auto()
    MOTOR_SPEED = auto()
    MOTOR_DIRECTION = auto()
    VALUES = auto()

    # STM Sensor subtypes
    RECALAGE = auto()
    HORIZONTAL = auto()

    # STM Pump subtypes
    FRONT = auto()
    REAR = auto()
    LEFT = auto()
    RIGHT = auto()

    # DYNAMIXEL subtypes

    # LIDAR subtypes
    LIDAR_STOP = auto()
    LIDAR_RESUME = auto()

    # General subtypes
    NONE = auto()

    def __int__(self):
        return self.value


class Doned(Enum):
    TODO = 0
    DONE = auto()
    ERROR = auto()
    REQUEST = auto()

    def __int__(self):
        return self.value


comTypeCmdKey = {}
for comtype in ComType:
    comTypeCmdKey[int(comtype)] = comtype

cmdKeys = {}
for cmd in Type:
    cmdKeys[int(cmd)] = cmd

subCmdKeys = {}
for subcmd in SubType:
    subCmdKeys[int(subcmd)] = subcmd

DonedCmdKey = {}
for doned in Doned:
    DonedCmdKey[int(doned)] = doned


def get_value(string: str) -> int:
    return abs(int(string))


class Command():

    def __init__(self, commands: str = ""):
        self.com_type: ComType = ComType.NONE

        self.type: Type = Type.NONE
        self.subtype: SubType = SubType.NONE

        self.value: list[int] = [0 for _ in range(4)]
        self.signed_value: list[bool] = [False for _ in range(4)]

        self.isDone: Doned = Doned.TODO

        self.convert_command(commands)

    @staticmethod
    def command_exist(command: str) -> bool:
        return not command or len(command) < 1

    @staticmethod
    def is_small_command(command: str) -> bool:
        return len(command) <= 1

    @staticmethod
    def valid_command(command: str) -> bool:
        return Command.command_exist(command) or command == "NONE"

    @staticmethod
    def is_wrong_value(value: list[str]) -> bool:
        return not all(v.isnumeric() for v in value)

    def convert_command(self, command: str) -> None:

        if self.valid_command(command):
            return

        match command[0]:
            case "D":
                self.com_type = ComType.DYNAMIXEL
                self.type = Type.ROUTINE
                if self.is_wrong_value(command[1:]):
                    self.value[0] = 0
                    return
                self.value[0] = get_value(command[1:])
                self.signed_value[0] = False
            case "L":
                self.com_type = ComType.ALL
                self.type = Type.RASP_LINK
            case "I":
                self.com_type = ComType.ALL
                self.type = Type.CMD_DEBUG
            case "S":
                self.com_type = ComType.ALL
                self.type = Type.START
                coordinates = command.split(';') 

                self.value[0] = get_value(coordinates[1][1:]) if len(coordinates) > 1 and coordinates[1][
                    1:].isnumeric() else 112
                self.value[1] = get_value(coordinates[2][1:]) if len(coordinates) > 2 and coordinates[2][
                    1:].isnumeric() else 112
                if len(coordinates) > 3 and coordinates[3][3:].isnumeric():
                    self.value[2] = get_value(coordinates[3][3:])
                    self.signed_value[2] = coordinates[3][2] == '-'
                else:
                    self.value[2] = 90
                    self.signed_value[2] = True

            case "M":
                self.com_type = ComType.MOTOR
                if self.is_small_command(command):
                    return
                self.type = Type.MOTOR
                match command[1]:
                    case "S":
                        self.subtype = SubType.MOTOR_SPEED
                        self.value[0] = get_value(command[2:])
                    case "D":
                        self.subtype = SubType.MOTOR_DIRECTION
                        self.value[0] = get_value(command[2:])
                    case "A":
                        self.type = Type.PID
                        match command[2]:
                            case "D":
                                self.subtype = SubType.PID_DISTANCE
                                param = command.split(';')
                                self.value[0] = get_value(param[1]) if len(param) > 1 and param[1].isnumeric() else 0
                                self.value[1] = get_value(param[2]) if len(param) > 2 and param[2].isnumeric() else 0
                                self.value[2] = get_value(param[3]) if len(param) > 3 and param[3].isnumeric() else 0
                            case "O":
                                self.subtype = SubType.PID_ANGLE
                                param = command.split(';')
                                self.value[0] = get_value(param[1]) if len(param) > 1 and param[1].isnumeric() else 0
                                self.value[1] = get_value(param[2]) if len(param) > 2 and param[2].isnumeric() else 0
                                self.value[2] = get_value(param[3]) if len(param) > 3 and param[3].isnumeric() else 0
                            case _:
                                self.subtype = SubType.NONE
                    case "O":
                        self.subtype = SubType.ODOMETER
                        self.value[0] = get_value(command[2:])
                    case "V":
                        self.subtype = SubType.VALUES
                        self.value[0] = get_value(command[2:])
            case "P":
                if self.is_small_command(command):
                    self.type = Type.PUMP
                    self.subtype = SubType.NONE
                    return
                self.com_type = ComType.ACTION
                match command[1]:
                    case "P":
                        self.type = Type.PUMP
                        match get_value(command[2]):
                            case 1:
                                self.subtype = SubType.FRONT
                            case 2:
                                self.subtype = SubType.REAR
                            case 3:
                                self.subtype = SubType.LEFT
                            case 4:
                                self.subtype = SubType.RIGHT
                            case _:
                                self.subtype = SubType.NONE
                        self.value[0] = get_value(command[3])
                    case "R":
                        self.type = Type.RELEASE
                        match get_value(command[2]):
                            case 1:
                                self.subtype = SubType.FRONT
                            case 2:
                                self.subtype = SubType.REAR
                            case 3:
                                self.subtype = SubType.LEFT
                            case 4:
                                self.subtype = SubType.RIGHT
                            case _:
                                self.subtype = SubType.NONE
                        self.value[0] = get_value(command[3])
            case "R":
                self.com_type = ComType.ALL
                self.type = Type.CMD_RESET
                self.subtype = SubType.NONE

            case "N":
                self.com_type = ComType.ACTION
                self.type = Type.NEMA
                self.subtype = SubType.NONE
                if self.is_small_command(command):
                    return
                self.value[0] = get_value(command[1:])
                
            case "A":
                self.com_type = ComType.ALL
                self.type = Type.LIDAR
                match command[1]:
                    case "0":
                        self.subtype = SubType.LIDAR_RESUME
                    case "1":
                        self.subtype = SubType.LIDAR_STOP
                    case _:
                        self.subtype = SubType.LIDAR_RESUME
            case "U":
                self.com_type = ComType.MOTOR
                self.type = Type.UNLOCK_WHEELS
                self.subtype = SubType.NONE

            case "C":
                self.com_type = ComType.MOTOR
                self.type = Type.MOVE
                self.subtype = SubType.COORDINATE_MOVE
                coordinates = command[2:].split(';')

                if self.is_small_command(coordinates):
                    self.subtype = SubType.NONE
                    return

                coordinates[0] = coordinates[0][1:]
                coordinates[1] = coordinates[1][1:]

                if self.is_wrong_value(coordinates[0:2]):
                    self.value[0] = -1
                    self.signed_value[0] = False
                    self.value[1] = -1
                    self.signed_value[1] = False
                    return

                self.value[0] = get_value(coordinates[0])
                self.signed_value[0] = coordinates[0].startswith('-')
                self.value[1] = get_value(coordinates[1])
                self.signed_value[1] = coordinates[1].startswith('-')
            case "O":
                self.com_type = ComType.MOTOR
                self.type = Type.MOVE
                self.subtype = SubType.ORIENTATION_MOVE
                self.value[0] = get_value(command[2:])
                self.signed_value[0] = command[2] == '-'
            case "T":
                self.com_type = ComType.ACTION
                self.type = Type.TIRETTE
                self.subtype = SubType.NONE
            case "F":
                self.com_type = ComType.ALL
                self.type = Type.CMD_STOP
                self.subtype = SubType.NONE
            case "Y":
                self.com_type = ComType.ALL
                self.type = Type.DELAY
                self.subtype = SubType.NONE
                self.value[0] = get_value(command[1:])
                self.signed_value[0] = False
            case "Z":
                self.com_type = ComType.NONE
                self.type = Type.ZONE_COLOR
                self.subtype = SubType.NONE
                self.value[0] = get_value(command[1])
                self.value[1] = get_value(command[2])
                self.value[2] = get_value(command[3])
                self.value[3] = get_value(command[4])
                for i in range(4):
                    self.signed_value[i] = False
            case "X":
                self.com_type = ComType.NONE
                self.type = Type.STARTING_SIDE
                self.subtype = SubType.NONE
                self.value[0] = get_value(command[1])
                self.signed_value[0] = False
            case "W" :
                self.com_type = ComType.MOTOR
                self.type = Type.MOTOR
                self.subtype = SubType.RECALAGE
                self.value[0] = get_value(command[1:])
                self.signed_value[0] = False
            case _:
                raise ValueError("Invalid command type")

    def __str__(self) -> str:
        return f"ComType={self.com_type}, Type={self.type}, SubType={self.subtype}, ValueA={self.value[0]}, SignedA={self.signed_value[0]}, ValueB={self.value[1]}, SignedB={self.signed_value[1]}, ValueC={self.value[2]}, SignedC={self.signed_value[2]}, ValueD={self.value[3]}, SignedD={self.signed_value[3]}, isDone={self.isDone}"

    def encode(self) -> str:
        return f"{int(self.com_type):01x}{int(self.type):02x}{int(self.subtype):02x}{self.value[0]:04x}{int(self.signed_value[0]):01x}{self.value[1]:04x}{int(self.signed_value[1]):01x}{self.value[2]:04x}{int(self.signed_value[2]):01x}{self.value[3]:04x}{int(self.signed_value[3]):01x}{int(self.isDone):01x}"

    def feedback_command(self) -> str:
        return f"[{self.encode()[:-1]}{1}]"

    @staticmethod
    def decode(cmd: str) -> 'Command':
        command = Command("NONE")
        command.com_type = comTypeCmdKey[int(cmd[0:1], 16)]
        command.type = cmdKeys[int(cmd[1:3], 16)]
        command.subtype = subCmdKeys[int(cmd[3:5], 16)]
        command.value[0] = int(cmd[5:9], 16)
        command.signed_value[0] = bool(int(cmd[9:10], 16))
        command.value[1] = int(cmd[10:14], 16)
        command.signed_value[1] = bool(int(cmd[14:15], 16))
        command.value[2] = int(cmd[15:19], 16)
        command.signed_value[2] = bool(int(cmd[19:20], 16))
        command.value[3] = int(cmd[20:24], 16)
        command.signed_value[3] = bool(int(cmd[24:25], 16))
        command.isDone = DonedCmdKey[int(cmd[25:26], 16)]
        return command

    @staticmethod
    def get_update_position_command(x: int, y: int, orientation: int) -> 'Command':
        command = Command("NONE")
        command.com_type = ComType.MOTOR
        command.type = Type.UP_POS
        command.subtype = SubType.NONE
        command.value[0] = int(x)
        command.signed_value[0] = False
        command.value[1] = int(y)
        command.signed_value[1] = False
        command.value[2] = int(orientation)
        command.signed_value[2] = True if orientation < 0 else False
        return command
