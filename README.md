# Corrected_SMD_to_FFA_Converter
A correction on a previous version.

The previous version would take an .smd animation* as an input, and a user input frame lengths argument, and encode an .FFA or .MGRP animation file.

The animations worked, but here and there, the model would 'pop' e.g. a back might jerk backwards as the game interpolated between custom animations.
The problem stemmed from I believe different but equivalent euler rotations in my custom animation.

So this version takes 2 files as arguments, the .smd and a default .ffa animation file for that character; when I 'forced' the smd to encode with a preference for the original ffa's rotation's the problem seemed to correct itself and I saw no more 'popping'.

*(created by custom animating an .smd model from FFX and exporting it via Blender's VALVE SOURCE TOOLS)
