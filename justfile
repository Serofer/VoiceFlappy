# Settings:
gdb_port := "12312"
exe_prog := "STM32_Programmer_CLI"
exe_gdbserver := "ST-LINK_gdbserver"
exe_gdb := "gdb"
exe_stlinkupgrade := "STLinkUpgrade.sh "

# Discover paths and names:
project_folder_path := justfile_directory()
project_name := file_name(justfile_directory()) # Project name is the same as the project folder name.
project_build_dir := project_folder_path / "build" / "debug" 
project_elf := project_build_dir / project_name + ".elf"

_default:
    just --list

# Use CMake to configure the program in debug mode.
configure:
    @echo Configuring...
    mkdir -p {{project_build_dir}}
    cmake -B {{project_build_dir}} -DCMAKE_GENERATOR=Ninja

# Use Ninja to compile the program in debug mode.
build:
    @echo Building...
    ninja -C {{project_build_dir}}

# Use Ninja to compile the program in debug mode with verbose output.
build_verbose:
    @echo Building...
    ninja --verbose -C {{project_build_dir}}

# Use Ninja to remove all build artifacts in debug mode.
clean:
    @echo Cleaning...
    ninja -C {{project_build_dir}} clean

# Erase STM32.
erase:
    @echo Erasing...
    {{exe_prog}} -c port=SWD freq=4000 -e all

# Flash firmware on STM32.
flash: build
    @echo Flashing...
    {{exe_prog}} -c port=SWD freq=4000 -w {{project_elf}}
    {{exe_prog}} -c port=SWD freq=4000 -rst

# Open uart monitor
uart_monitor port="/dev/ttyACM0":
    {{exe_prog}} -c port={{port}} br=115200 P=NONE console

# Start ST-Link debug server.
debug_server:
    @echo Starting debug server..
    {{exe_gdbserver}} -d -v -t -e -cp $(dirname $(which {{exe_prog}})) -p {{gdb_port}}

# Launch GDB, connect to debug server, flash, and halt at main.
gdb: build
    {{exe_gdb}} {{project_elf}} \
    --eval-command="set pagination off" \
    --eval-command="tui enable" \
    --eval-command="echo \n Connecting to target remote :{{gdb_port}}...\n\n" \
    --eval-command="target remote :{{gdb_port}}" \
    --eval-command="echo \n Flashing..\n\n" \
    --eval-command="load" \
    --eval-command="echo \n Resetting and running to main..\n\n" \
    --eval-command="b main" \
    --eval-command="monitor reset" \
    --eval-command="c"

rapid_test:
    {{exe_stlinkupgrade}}
    just flash
    -just uart_monitor
    just erase
