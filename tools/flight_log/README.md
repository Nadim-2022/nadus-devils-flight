# Flight log saver

Gets the flight log off the Pico into a csv file, instead of copy paste from the serial terminal.

Close the serial terminal first, only one program can have the port open.
Keep the Pico powered after landing, the log is in RAM only.

```
pip install pyserial
python3 save_log.py                      # saves logs/flight_<date>_<time>.csv
python3 save_log.py --name hover_test    # adds a note to the file name
python3 save_log.py --summary            # also prints length, arms, max tilt, height, hold drift
python3 save_log.py --port /dev/ttyACM1
```

If the port won't open: `sudo usermod -aG dialout $USER`, then log out and back in.
