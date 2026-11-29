* Shared device models for the EENG3910 final project simulations
* Generic red LED, fitted to Vf ~ 1.85 V at 3 mA (typical 5 mm red LED datasheet range 1.8-2.2 V)
.model DRED D(IS=1e-18 N=2 RS=5 BV=5 CJO=20p)
* STM32 GPIO push-pull output: ideal switch to VDD with ~30 ohm output resistance
* (datasheet: VOH >= VDD-0.4 V at 8 mA, i.e. <= 50 ohm; 30 ohm is a typical estimate)
.model SWGPIO SW(RON=30 ROFF=1e9 VT=0.5 VH=0.1)
.model SWSHORT SW(RON=0.05 ROFF=1e9 VT=0.5 VH=0.1)
