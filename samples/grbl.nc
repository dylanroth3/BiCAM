(Sample for Grbl machines: engraves a rounded rectangle and a circle)
(Zero X/Y at the lower-left corner, Z0 on the top of the stock)
G21 G90 G17
G0 Z5
M3 S10000
G0 X10 Y5
G1 Z-0.5 F100
G1 X50 F400
G3 X55 Y10 I0 J5
G1 Y30
G3 X50 Y35 I-5 J0
G1 X10
G3 X5 Y30 I0 J-5
G1 Y10
G3 X10 Y5 I5 J0
G0 Z5
G0 X38 Y20
G1 Z-0.5 F100
G2 X38 Y20 I-8 J0 F400
G0 Z5
M5
G0 X0 Y0
M30
