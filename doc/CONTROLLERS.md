# Controllers

`ControllerSelector` picks each controller's bindings by looking for a piece of text in the name that the Driver Station reports. Upper and lower case do not matter. A controller with no match gets no bindings. The Driver Station can rename a controller, so keep the matching text in any new name.

| Controller | Text to match | Reported name | Basis | Used as |
|---|---|---|---|---|
| Xbox One Elite 2 | `XBOX` | `Xbox One Elite 2 Controller` | Measured: FIRST Driver Station alpha 8 | Driver or operator |
| RadioMaster Zorro | `Zorro` | Contains `Zorro` | Derived: EdgeTX source. Measured on the 2025 NI Driver Station | Driver |
| RadioMaster TX16S | `TX16S` | Contains `TX16S` | Derived: EdgeTX source | No bindings |

The numbers below are the raw axes and buttons that the bindings read, counted from 0:

| Controller | Axes | Buttons |
|---|---|---|
| Xbox | 0 left X, 1 left Y, 2 right X, 3 right Y, 4 left trigger, 5 right trigger | 1 B, 9 left bumper |
| Zorro | 0 left X, 1 left Y, 4 right X, 5 right Y | 4 switch E up, 6 button G |

The Zorro sends its channels 1 to 8 as axes 0 to 7 and channels 9 to 32 as buttons 0 to 23. The model selected on the radio decides which stick or switch drives each channel, so a different model can change this table.
