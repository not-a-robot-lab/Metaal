Hybrate Texture Synth Voice for Eurorack.

3 virtual squarewave oscillators sent to a XOR gate , output thru a VCA.

XOR out is the square wave before the VCA. XOR in is the forth input of the XOR gate. 

Sync resets the phase of all 3 squarewaves.

Amp out is a buffered version of the Amp in (buffered mult)

Using AVR16DD14 (1 euro) and a TL072 dual opamp.

Amp CV is sent to an internal comparator in the avr16DD14 to check if it is near ground. then the output is made silent so the VCA does not need to be calibrated.
