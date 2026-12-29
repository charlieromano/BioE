#define CMD_MAX_LENGTH 64
#define CMD_LINE_TERMINATOR "\r\n"

"/0" // /n: Device address; n=0
"/0S1500D0R" //Dpppp: Pump 1 runs clockwise.
"/0gGR" //G: Repeat infinite
"/0gG5R" //Gn: Repeat 5 times
"/0I11R" //Pump 1 and 2 on
"/0IR" //LED Off (lowercase ‘L’) 
"/0LR" //LED On (uppercase ‘L’)
"/0LM1000IR" //Wait n milliseconds. Led ON 1s
"/0T" //T: Terminate program
"/0S14552455D01I11M10000I00R" // Example program: To run 2 pumps in contrary directions for 10 s with 1.5 V, then stop.
"/0gS1455D0I10M2000S2999D1I01M5000G3I00R" // Example program: To run one pump with 1.5 V for 2 s clockwise then stop it and run pump 2 with 3.3 V counter clockwise for 5 s, repeat this 3 times, then stop both pumps
