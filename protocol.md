# PC-Robot UART Communication Protocol Specification

This document details the exact bytes sent and received between the PC Controller and the Smart Robot over the 9600-baud wireless UART interface. 

## Communication Rules
- **Baud Rate**: 9600 bps.
- **Format**: 8 Data bits, No Parity, 1 Stop bit (8N1).
- **Architecture**: The PC is the Commander, the Robot is the Executor. 
- **Queueing**: The robot has a command cache size of **2**. The PC should not send more than 2 execution commands at once without waiting for a `'D'` (Done) response.
- **Mandatory Completion**: The robot MUST always send a `'D'` (Done) when a movement command finishes or is aborted, even if preceded by an `'O'` (Obstacle) or `'N'` (No Line) response. This ensures the PC can always track which command segment was active.

---

## 1. Commands (PC $\to$ Robot)

All commands are single ASCII characters (case-sensitive).

| ASCII Character | Hex | Name | Description |
| :--- | :--- | :--- | :--- |
| `'f'` | `0x66` | Forward | Drive forward until the next crossing (Line Mode) or for 500ms (Manual Mode). |
| `'b'` | `0x62` | Backward | Drive backward until the previous line (Line Mode) or for 500ms (Manual Mode). |
| `'l'` | `0x6C` | Left 90 | Spin left in place until the middle sensor aligns with the new line. |
| `'r'` | `0x72` | Right 90 | Spin right in place until the middle sensor aligns with the new line. |
| `'x'` | `0x78` | Exit Node | Drive forward slightly to leave a crossing node (Line Mode). |
| `'S'` | `0x53` | Sensor Request | Asynchronously request the current sensor state. The robot responds instantly without queueing. |
| `'C'` | `0x43` | Clear Cache | Instantly abort the current operation, stop motors, and clear the 2-command queue. |

---

## 2. Responses (Robot $\to$ PC)

All responses are single ASCII characters, EXCEPT for the Sensor Data packet which is 4 bytes total.

| ASCII Character | Hex | Name | Description |
| :--- | :--- | :--- | :--- |
| `'H'` | `0x48` | Handshake | Broadcasted by the robot when the physical Switch 1 is toggled. The PC must wait for this before sending commands to ensure the connection is alive. |
| `'A'` | `0x41` | Acknowledge | Sent by the robot immediately when a movement command (`f,b,l,r,x`) is successfully placed into the robot's queue. |
| `'D'` | `0x44` | Done | Sent by the robot when a movement command finishes executing (e.g., arrived at the crossing, finished turning). |
| `'N'` | `0x4E` | No Line | Sent by the robot when a movement command (`f` or `b`) stops because it drove off the line entirely (all 3 sensors detect white, e.g. entered a station). |
| `'E'` | `0x45` | Error | Sent by the robot if an unknown command character is received. |
| `'O'` | `0x4F` | Obstacle | Sent by the robot if it is driving forward (`'f'`) and an obstacle appears < 30cm away. The robot stops and drops the current command. |
| `'s'` | `0x73` | Sensor Data | Start byte for a 4-byte sensor packet. Followed strictly by 3 data bytes (see Section 3). |

---

## 3. Sensor Data Packet (`'S'` Command Response)

When the PC sends `'S'`, the robot responds with a 4-byte packet.

**Byte 0**: `'s'` (`0x73`) - Packet Start Marker  
**Byte 1**: Line Sensor Data
- Bits `[7:3]`: `00000` (Padding)
- Bit `[2]`: Left Sensor (`sensor_l`)
- Bit `[1]`: Middle Sensor (`sensor_m`)
- Bit `[0]`: Right Sensor (`sensor_r`)
*Note: `0` = Black Line detected, `1` = White Ground detected.*

**Byte 2**: Ultrasonic Distance (Upper 8 Bits)
- Bits `[7:0]`: `distance_val[15:8]`

**Byte 3**: Ultrasonic Distance (Lower 8 Bits)
- Bits `[7:0]`: `distance_val[7:0]`
*Note: The 16-bit distance value represents the echo pulse width scaled down (specifically shifted right by 4 from the cycle count at 100MHz). A smaller value means the obstacle is closer.*

---

## 4. Standard Transaction Flows

### 4.1 Initializing Connection
1. Robot boots up. PC starts script and listens.
2. User flips Switch 1 on Robot.
3. Robot $\to$ PC: `'H'`
4. PC is now ready to send commands.

### 4.2 Standard Movement (Line Following)
1. PC $\to$ Robot: `'f'`
2. Robot $\to$ PC: `'A'` (Command accepted into queue)
3. Robot drives...
4. Robot $\to$ PC: `'D'` (Robot has arrived at the next crossing)

### 4.3 Obstacle Encountered
1. PC $\to$ Robot: `'f'`
2. Robot $\to$ PC: `'A'`
3. Robot drives...
4. Obstacle detected! Robot stops.
5. Robot $\to$ PC: `'O'` (Obstacle Notification)
6. Robot $\to$ PC: `'D'` (Done/Aborted notification for current command)
7. **Robot clears its own command cache automatically.**
8. PC receives `'O'` then `'D'`, knows the obstacle's location, and can send new instructions from `ST_IDLE`.

### 4.4 No Line Encountered (Station)
1. PC $\to$ Robot: `'f'`
2. Robot $\to$ PC: `'A'`
3. Robot drives...
4. Sensors see all white (off the line). Robot stops.
5. Robot $\to$ PC: `'N'` (No Line Notification)
6. Robot $\to$ PC: `'D'` (Done notification for current command)
7. PC knows the robot is in a station and can proceed.

### 4.5 Station Exit (U-Turn)
1. PC $\to$ Robot: `'l'` or `'r'`
2. Robot $\to$ PC: `'A'`
3. Robot spins in place until the middle sensor detects the line again (approx 180 degrees).
4. Robot $\to$ PC: `'D'`
5. Robot is now lined up and ready to exit the station.


# Station Afhandeling (Station Handling)

Hier is de procedure voor de PC software (Route Planner) om het in- en uitrijden van een laadstation (of elk ander doodlopend eindpunt) correct af te handelen.

## Procedure Beschrijving

Wanneer de robot een station inrijdt, volgt hij de lijn (vooruit met `'f'` of achteruit met `'b'`) totdat hij de lijn volledig verlaat en alle sensoren wit detecteren. Op dat moment stopt de robot automatisch en stuurt hij de nieuwe off-line status: `'N'` (No Line) in plaats van de gebruikelijke `'D'`. 

Zodra de computer het `'N'` bericht ontvangt, is bevestigd dat de robot succesvol in het station staat (off-line).

Om het station weer te verlaten en terug te keren in het doolhof, moet de computer de volgende opeenvolging van commando's sturen:

1. **Lijn opzoeken / Omdraaien:** De robot staat momenteel stil in het station en registreert geen lijn (alle sensoren wit). De computer stuurt direct een draai-commando (bijv. `'l'` voor links of `'r'` voor rechts). 
   *Belangrijk:* Omdat er op dit moment geen lijn te zien is, zal de robot om zijn as beginnen te draaien totdat de middelste sensor de bestaande aanvoerlijn (waarover hij het station is binnengekomen) weer oppikt. Dit resulteert effectief in een automatische **180-graden rotatie** (U-turn)!
2. Zodra de draai compleet is en de robot weer recht op de lijn staat, stuurt hij `'D'`.
3. **Wegrijden:** De robot staat nu vooruit gericht en klaar op het pad. De computer stuurt het commando `'f'` om de robot vooruit te laten rijden totdat hij de eerste normale kruising weer bereikt (en `'D'` stuurt).

---

## Visualisatie (Sequence Diagram)

```mermaid
sequenceDiagram
    participant PC as PC Controller
    participant Robot as Smart Robot

    Note over PC, Robot: 1. Inrijden van het station
    PC->>Robot: Stuur 'f' of 'b' (Rijd naar station)
    Note over Robot: Robot volgt de lijn
    Note over Robot: Robot verlaat de lijn volledig (sensoren 111)
    Robot-->>PC: Ontvang 'N' (No Line)
    Robot-->>PC: Ontvang 'D' (Done)

    Note over PC, Robot: -- Robot staat nu geparkeerd in het station --

    Note over PC, Robot: 2. Omdraaien (180 graden draai)
    PC->>Robot: Stuur 'l' of 'r' (Draaien)
    Note over Robot: Robot begint te draaien
    Note over Robot: Blijft draaien bij gebrek aan kruisende lijn
    Note over Robot: Lijn weer gevonden na 180 graden
    Robot-->>PC: Ontvang 'D' (Succesvol omgedraaid)

    Note over PC, Robot: 3. Terug naar het doolhof
    PC->>Robot: Stuur 'f' (Vooruit)
    Note over Robot: Volgt lijn tot de eerste kruising
    Robot-->>PC: Ontvang 'D' (Kruising bereikt)
```