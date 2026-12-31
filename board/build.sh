#!/bin/sh
# Rebuilds the KiCad project from circuit.py and checks it. The reports and pictures go to out/
cd "$(dirname "$0")" && mkdir -p out && ./kicad.sh sh -ec '
    python3 make_schematic.py
    kicad-cli sch export netlist --format kicadsexpr -o out/interceptor.net interceptor.kicad_sch
    python3 make_pcb.py
    kicad-cli sch erc --severity-all -o out/erc.txt interceptor.kicad_sch
    kicad-cli pcb drc --severity-all --schematic-parity -o out/drc.txt interceptor.kicad_pcb
    kicad-cli sch export pdf -o out/schematic.pdf interceptor.kicad_sch
    for side in F B; do kicad-cli pcb export svg --mode-single --page-size-mode 2 --exclude-drawing-sheet -l $side.Cu,$side.Mask,$side.SilkS,Edge.Cuts -o out/$side.svg interceptor.kicad_pcb; done
'
# Factory files, and the board at its real size on Letter paper: print at 100 %, then lay the parts on it
./kicad.sh sh -ec '
    rm -rf out/factory && mkdir out/factory
    kicad-cli pcb export gerbers -l F.Cu,B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts -o out/factory/ interceptor.kicad_pcb
    kicad-cli pcb export drill --excellon-separate-th -o out/factory/ interceptor.kicad_pcb
    kicad-cli pcb export svg --mode-single --page-size-mode 2 --exclude-drawing-sheet --black-and-white -l F.Mask,F.Fab,F.SilkS,Edge.Cuts -o out/print.svg interceptor.kicad_pcb
    kicad-cli pcb render --side top --zoom 0.95 -w 1600 -h 1300 --background opaque -o out/top.png interceptor.kicad_pcb
'
cd out && rm -f factory.zip && (cd factory && bsdtar -a -cf ../factory.zip *)
rsvg-convert -f pdf --page-width 11in --page-height 8.5in --left 90mm --top 65mm -o print.pdf print.svg
