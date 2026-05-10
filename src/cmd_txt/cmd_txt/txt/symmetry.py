def is_comment(line):
    return line.startswith("#")

def is_coordinate(line):
    return line.startswith("C;")

def is_angle(line):
    return line.startswith("OR")

def is_start(line):
    return line.startswith("START")

def is_move(line):
    return is_coordinate(line) or is_angle(line)

def not_valid_line(line):
    return not is_move(line) and is_comment(line)

def process_line(line):
    if is_coordinate(line):
        return f"C;{line.split(";")[1]};Y{3000-int(line.split(";")[2][1:])}"
    if is_angle(line):
        return f"OR{"+" if line[2] == "-" else "-"}{line[3:]}"
    if is_start(line):
        return f"START;{line.split(";")[1]};Y{3000-int(line.split(";")[2][1:])};{line.split(";")[3]}"
    return line

def symetry():
    inport_path = input("Enter the path to the input file: ")
    export_path = input("Enter the path to the output file: ")
    export_file = open(f"{export_path}.txt", 'w')

    with open(f"{inport_path}.txt", 'r') as f:
        lines = f.readlines()
        for line in lines:
            line = line.strip()
            if not_valid_line(line):
                export_file.write(line + "\n")
                continue
            export_line = process_line(line)
            export_file.write(export_line + "\n")

if __name__ == '__main__':
    symetry()