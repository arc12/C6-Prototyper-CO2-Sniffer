# CO2 Sniffer
A mobile/hand-held device based on the same logging framework as other "C6 Prototyper" devices but intended to be under manual control via BT Serial from a phone. Messages comprise short (up to 10 characters) location codes which trigger a measurement protocol (see below), with the results being reported to the BT Serial and data logged to the Flash as normal.

The SCD4x CO2 sensor is intended to be within the end region of a long hollow "wand" of overflow/waste pipe with a small fan to draw in air.

The measurement protocol consists of:
- fan runs (setting FAN_DUR) to draw air into the sampling tube
- wait for CO2 to diffuse into the sensor (setting WAIT_DUR)
- a measurement comprising a number of samples (setting N_SAMPLES) taken at 5s intervals
  - if the relative deviation (sd/mean) of the samples is below threshold (setting RD_THR) then return to waiting
  - else repeat the measurement process until either the threshold is met or the maximum number of attempts is reached (setting MAX_TRIES)

The SCD4x is run in continuous mode with a 5s interval and the logger simply waits for it to indicate data is ready before requesting the reading. This means that the first sample will actually be of the CO2 level slightly sooner than WAIT_DUR after the fan turns off.

### Concerning the Settings
The relative deviation threshold concept was used to attempt to assess how far the ambient CO2 has translated to a measurement change, with a presumption that a relative error is acceptable. This does, however, come with some issues/caveats.

Take care to consider the inter-relation between N_SAMPLES and RD_THR and the effect of sensor variations. For an equilibrated sensor, a sequence of SCD4x readings at 5s intervals are generally quite close but the readings wander over a period of e.g. 5-10 minutes to typically give about +/-20ppm for a SCD41. A larger number of samples will increase the contribution of sensor wander; generally keep the duration of N_SAMPLES less than 1 minute. Sensor wander also becomes a large contributor to relative deviation at low CO2 concentrations (e.g. towards ambient atmosphere).

For N_SAMPLES=5, even well-equilibrated cases can give a RD of close to 1% for some sampling events in ambient atmospheric air. Granted, only 5 samples gives rise to a rather shakey statistic!

## Calibration
This uses the "forced calibration" model of the SCD4x. The device should be in clean outside air and given plenty of time to equilibrate CO2 levels (NB the temp offset does not affect the accuracy of the CO2 readings, so I suppose the actual temp does not also). The calibration process asserts the reference CO2 ppm as in the SCD4x settings.

## Oddities
Since the logging framework intended for cyclic/automated running has been co-opted, there are some irrelevant left-overs:  
- there is still a core loop interval setting, but this is ignored.
- battery voltage self-checking is performed each cycle ("modulo" KConfig is irrelevant).
- "live" readings from the web-server interface do not apply the measurement protocol, simply taking a single reading from the SCD4x.

## BLE Support
Is via HM-11. See source code for its firmware configuration.

## Battery Life
SCD4x in continuous operation in "high precision" mode (5s reading) requires 15mA (mean).  
Fan needs ~100mA intermittant.

=> something over 2 days operation time (longer use time if put to sleep between activity).

### PPK2 Measurements
HM-11 is connected in all cases.
**SCD4x running (5s period), HM-11 asleep, ESP32 running**  
Mean 31mA, steady with BLE advertising spikes

**SCD4x running (5s period), no BT connection (but HM-11 awake), ESP32 running, no WS:**  
Mean 51mA; SCD4x measuring 86mA; baseline ESP32 39mA.

**+WS running**  
Mean 109mA; baseline ESP32 97mA

**Put to sleep**  
Sleep command over BT puts ESP32 to sleep (and SCD4x to standby) but leaves HM-11 active: mean 9.5mA.
Disconnect BT then => mean 323uA. (AT+ADVI5)

**Sampling - Full Cycle**  
See "PPK2 Sampling.png". Starts off with HM-11 asleep - two lone advertising peaks followed by a series of close peaks arising from the connection being established then step up in current once the HM-11 is "up".

A couple of SCD4x measurements occur before I initiated a cycle and the fan kicks in giving a total current of ~125mA. An SCD4x measurement overlaps giving peak current of 237mA but the average during the overlap is only 170mA.

The 30s wait period includes 7x SCD4x measurement bursts and these are followed by bursts with "low grass" as I2C requests are made to get the data ready status, with a final few spikes from the last data read from the SCD4x before the ESP32 returns to waiting, while the SCD4x continues in periodic mode.