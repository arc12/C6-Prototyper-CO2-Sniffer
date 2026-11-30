# CO2 Sniffer
A mobile/hand-held device based on the same logging framework as other "C6 Prototyper" devices but intended to be under manual control via BT Serial from a phone. Messages comprise short (up to 10 characters) location codes which trigger a measurement protocol (see below), with the results being reported to the BT Serial and data logged to the Flash as normal.

The SCD4x CO2 sensor is intended to be within the end region of a long hollow "wand" of overflow/waste pipe with a small fan to draw in air.

The measurement protocol consists of:
- fan runs (setting FAN_DUR)
- wait for CO2 to diffuse into the sensor (setting WAIT_DUR)
- a measurement comprising a number of samples (setting N_SAMPLES)
  - if the relative deviation (sd/mean) of the samples is below threshold (setting RD_THR) then return to waiting
  - else repeat the measurement process until either the threshold is met or the maximum number of attempts is reached (setting MAX_TRIES)

The SCD4x is run in continuous mode with a 5s interval and the logger simply waits for it to indicate data is ready before requesting the reading. This means that the first sample will actually be of the CO2 level slightly sooner than WAIT_DUR after the fan turns off.

## Calibration
This uses the "forced calibration" model of the SCD4x. The device should be in clean outside air. The calibration process asserts the reference CO2 ppm as in the SCD4x settings.

## Oddities
Since the logging framework intended for cyclic/automated running has been co-opted, there are some irrelevant left-overs:  
- there is still a core loop interval setting, but this is ignored.
- battery voltage self-checking is performed each cycle ("modulo" KConfig is irrelevant).
- "live" readings from the web-server interface do not apply the measurement protocol, simply taking a single reading from the SCD4x.

## Battery Life
SCD4x in continuous operation in "high precision" mode (5s reading) requires 15mA.  
ESP32-C6 without WiFi needs about 25mA?  
Fan needs ~100mA intermittant.

=> something over 2 days operation time (longer use time if put to sleep between activity).