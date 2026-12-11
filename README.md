# 100mph\_RC\_Car



This project is a custom-built 1/10 RC car designed with the goal of reaching 100mph. It contains considerable electrical and mechanical constraints and features, prioritizing speed and safety.

(add current car pic here)


### Mechanical Architecture Summary:

(add similar basic overview is electrical)





### Electrical Architecture Summary:



The battery pack is made from Li 18650 cells in series to supply an around 5400 kV brushless DC motor. Communication is done through a 2.4GHz ELRS receiver and transmitter, using the UART CRSF protocol to translate from receiver to VCU, which is based around an ESP32-S3. Additionally the car features a custom BMS, PDM, time of flight sensor, motor shutdown circuit, and wifi telemetry. Future additions could include making a custom hand-controller, implementing a long-range camera for further travel, and adding additional features such as a GNSS module and IMU. The current goal of development though is to achieve higher speed minimally, without sacrificing performance or car saftey.



Individual overviews and details of each electrical section will be added upon confirming functionality following testing.

