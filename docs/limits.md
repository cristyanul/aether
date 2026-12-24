# What Aether can and cannot sense

**Nothing on this page was measured on the boards with this version.** Each number is marked:

- **simulation**: a test program on a computer, with made-up radio conditions. The name of the test is given. Run all of them with `./test/run_host_tests.sh`. "One-time simulation" means a run made during review; it is not in the repository.
- **emulator**: processor work counted in an emulator of the S3 (`tools/s3_core_test.sh`). The real chip is slower by an unknown amount.
- **calculation**: shown here.

Words used: **CFO** (carrier frequency offset) is the small frequency error of a transmitter. It stays almost the same when the device changes its address. A **false alarm** is an alarm with nothing behind it.

"Before" means the firmware before these changes.

## The sensing paths

| Path | What physics allows | Before | Now | How the number was obtained |
|---|---|---|---|---|
| CFO accuracy | The best any method can do with one packet: 70.8 Hz for a short one (104 bits), 10.3 Hz for a long one (376 bits), at a good signal (20 dB above noise). | No usable value: the program ran out of memory on every packet, and addresses never matched. | 77 Hz short, 12.6 Hz long. At a weaker signal (12 dB) 183 Hz, short. | simulation, `test/cfo_core_test.c` |
| CFO hits per device | One receiver hears two of the three Bluetooth advertising channels at once. It cannot hear while it does something else. | About one packet per 2 hours (A). | About 1 to 2 per second at best (B). The C6 gets one average per device every 5 s. | calculation, from emulator and simulation inputs |
| Wrong link between an old and a new address | Two transmitters whose frequency errors differ by less than the measuring noise look the same. No method can separate them. | No link was ever made. | A stranger inherits your trust after you leave in 2.3 % of runs, and in 6.1 % if phones' frequency errors are close together. After an address change the trust follows the right device in 97.7 to 99.7 % of runs, and a stranger in at most 0.75 %. | simulation, `test/detect_core_test.c`, 5 strangers, 2,000 runs each |
| Spectrum: how steady a level is | An average of K independent pieces still varies by about 1 part in the square root of K. One receiver sees 40 MHz of the 80 MHz band at a time. | 4 pieces per step: about 50 % (C). | 6.9 % for one capture, about 4 % for the three used (C). | simulation, `test/spec_core_test.c`, and calculation |
| Spectrum: air time used | Looking costs time that the S3 then does not listen. | 12.8 µs of signal per step (C). | 1.23 ms per step, 96 times more. A look at the whole band takes about 0.3 s, about 8 to 10 % of the S3's time. | calculation, and emulator |
| Jam detection delay | It takes several looks to tell jamming from a short burst. Silence only counts when frames that should arrive do not. | The radio board's signal never raised an alarm, and in Silent Sensor a jammer was not found (D). | A jammer across the whole band: 10 to 40 s; on average 13 s with 802.15.4 sensing, 20 s with the S3 alone. In a very quiet place 60 to 90 s. The alarm ends within 15 s of the jammer. | simulation, `test/jam_core_test.c` |
| Towers: "you moved" while standing still | A weak tower is often missed in a scan by chance. It cannot be zero. | 197 of 200 one-hour runs with two towers of nearly equal strength (D, one-time simulation). | 0 of 200 in that case. 200 days standing still: 1 or 2 false moves with 5 towers heard, 0 with 12 or 23. | simulation, `test/lte_guard_test.c` |
| Shared radio time on the C6 | One receiver. The shares of Bluetooth, Wi-Fi and 802.15.4 add up to at most all of the time. | The same shares, but the 802.15.4 energy measurement was stopped before it finished (D). | Bluetooth scan: 25 ms of every 100 ms for ordinary advertisements, and 15 ms for the long-range kind. 802.15.4 in Silent Sensor: 40 ms of about every 500 ms, one of 16 channels at a time. Wi-Fi gets what the chip's sharing logic leaves. | calculation from the settings in the code; the real split is not known |
| Follower and tracking tag delay | A follower and a neighbour look the same until your surroundings change. | The same rule, but with false alarms from false LTE movement and from Aether's own decoys. | 3 changes of surroundings in windows of 45 s: at least 2 to 3 minutes of changing surroundings (E). Never while nothing changes. | calculation from `main/detect_core.c` |

### Distance to the physical limit

"Bound" is the best any receiver of this kind could do. "Factor" is how far Aether is from it. *Estimate* means that a number in the row was assumed, not computed or simulated. "One-time" simulations are not in the repository.

| Path | Bound | Reached | Factor | What keeps it there | How obtained |
|---|---|---|---|---|---|
| Crystal offset, one packet at 20 dB | 70.8 Hz short, 10.3 Hz long | 77.1 Hz, 12.6 Hz | 1.1, 1.2 | At the limit | simulation, `test/cfo_core_test.c` |
| Listening for crystal offsets, share of the S3's listening time | 100 % on two channels | 39 % quiet, 15 to 23 % with traffic | 2.6; 4 to 7 | Memory for the capture, processor time | emulator, and calculation |
| The same, share of all time | 100 % | 26 % quiet | 3.8 | Towers and spectrum need their time | calculation, and simulation |
| Wrong link to a stranger | not zero: equal crystals look equal | 2.3 %, or 6.1 % if close together | no known bound | Drift of the crystals | simulation, `test/detect_core_test.c` |
| Bluetooth on the C6 | 100 % if nothing else listens | 25 % ordinary, 15 % long range | 4; 6.7 | Shared with Wi-Fi and 802.15.4 | calculation from the settings |
| Wi-Fi on the C6 | the rest of the time, 1 of 13 channels | not known | not known | The chip's sharing logic | needs hardware |
| 802.15.4 energy | 100 % of the time, 1 of 16 channels | about 8 % | 13 | Shared with Bluetooth and Wi-Fi | calculation from the settings |
| Follower or tag, delay | 3 changes of surroundings: 2.25 min | 2.25 to 3 min | up to 1.3 | Windows of 45 s | calculation, and one-time simulation |
| ... with 4 trusted devices on you and 2 strangers passing per 45 s | 3.2 min | 11.2 min | 3.5 | Finding it sooner means false alarms at home | one-time simulation |
| Towers: one look at the whole range (EU) | 0.07 s of air | 620 s the first time, then a full circle in 1,922 s | about 9,000; 29,000 | The vendor's search, memory, shared time | bound: *estimate* (4.4 ms per retune); reached: simulation, `test/lte_sched_test.c`, *estimate* of 0.15 s per step |
| Tower sensitivity | about -6 dB, what phones must handle | 90 % of cells at about +3 dB | about 9 dB | The vendor's search looks once and does not average | *estimate* from memory of the standard; one-time simulation |
| Following tower, in a town | every trip | 298 of 300 trips | 1.01 | At the limit | simulation, `test/lte_guard_test.c` |
| Spectrum, steadiness of a level | 7.2 % for one capture | 6.9 %; 4 % for three | 1 | At the limit | simulation, `test/spec_core_test.c`; the bound is an approximation |
| Spectrum, air looked at | 40 of 80 MHz all the time | 1.23 ms per centre every 3 s: 0.04 % | about 1,200 | The S3 listens for crystal offsets instead | calculation |
| Jammer, delay | 1.4 to 7 s of missing frames | 13 s; S3 alone 20 s | 2 to 14 | One access point must not be missed by chance; 8 loud measurements in a row | bound: calculation for 10 to 2 frames/s; reached: simulation, `test/jam_core_test.c` |
| Weakest jammer, 802.15.4 | 6.6 dB below the noise | 25 dB above the quiet level | 32 dB | Ordinary traffic swings by 20 dB (*estimate*, claimed for an earlier version) | calculation |
| Jammer on one Wi-Fi channel | visible | never reported | unlimited | It looks like a microwave oven, or an access point switched off | reading of the code |
| Drone control link that hops (ELRS) | 3 hops: 24 to 120 ms | 95 % of strong links within 23 to 40 s at 150 to 500 Hz, 50 s at 100 Hz, 79 s at 50 Hz | about 400 to 1,500 | One look of 64 ms every 3.3 s | simulation, `test/vtx_core_test.c`; packet lengths are *estimates* |
| Drone Remote ID over Wi-Fi | every frame received | every frame received while the C6 is on its channel | 1 per frame | The channel changes | test, `test/drone_detect_test.c` |
| Drone video at 2375 and 2505 MHz | one look | three looks in a row, about 7 to 10 s, up to about 15 s | - | Phones send there in bursts | calculation, and `test/vtx_core_test.c` |

### The calculations

**(A)** The old program listened 205 µs on each of 3 channels every 10 s. A packet needs at least 104 µs. For a device that advertises 5 times a second: (205 − 104) / 200,000 = 0.05 % per channel, so 0.15 % per 10 s. That is one packet in about 1.8 hours.

**(B)** One capture lasts 1.15 ms. Converting it takes 1.44 ms and searching it 0.36 ms (emulator, at one instruction per cycle). So the S3 captures 39 % of its listening time. It listens about 67 % of the time (simulation, `test/lte_sched_test.c`). A packet of 0.2 ms is caught whole if it starts in the first 0.95 ms of a cycle of 2.95 ms: 32 %, times 67 %, is about 20 % per packet. The same device sends 10 packets a second on the two channels. That is about 2 a second. Noise, other devices and a slower real chip lower it.

In quiet air the page's "CFO listening" share should be about 25 % (39 % of 67 %).

**(C)** Before: 4 pieces of 128 samples, 40 million samples a second: 12.8 µs, and 1 / √4 = 50 %. Now: 3 captures of 16,380 samples: 1.23 ms, and 6.9 % / √3 = 4 %.

**(D)** From the review of the old firmware (simulation and reading of the code).

**(E)** A device must be present in a window and in the one before it, three times, with most other devices replaced each time. The level of the device must count as close (-70 dBm or stronger).

## Limits by function

### Following: people, phones and tags

- Only devices that transmit are seen: Bluetooth advertisements and Wi-Fi searches ("probe requests").
- Somebody who travels with you by chance (same bus, same office) looks like a follower.
- Aether notices changing surroundings, not your movement. Where people pass by (café, station), a device that stays near you can be flagged while you stand still.
- Your own devices can be flagged after they change address, above all without the S3, which provides the CFO.
- "I'm safe" at a second place can push out devices learned at the first. The list holds 32. Trust that you tapped yourself is not pushed out.
- Trust for a device with a changing address lasts until the change or a restart, unless Aether follows it. A wrong link can give the trust to a stranger (see the table).
- A wrong link can also delay an alarm: by one step, or in a chain of wrong links by up to 2 changes of surroundings. In rare cases a tap on "Trust" on an old entry stops the correction.
- A wrong link can be undone only until the old entry is pushed out of the full table.
- Trust learned just after a start can be lost in a crowd: half of the 384 places are for trusted devices and for those that stayed with you, and the trusted ones not heard for longest go first.
- Among 250 devices around, a follower was found in 95 to 100 % of runs, with strangers who stay 25, 40 or 60 s (simulation, `test/detect_core_test.c`, 20 runs each). If it is heard in only 5 of 100 seconds, in about 90 % (one-time simulation). If about 200 or more are around and nearly all of them close, it can be missed.
- A stranger who stays close to you through 3 changes of surroundings is flagged like a follower. In a crowd this now happens more often, because Aether no longer forgets these people: with 80 around, of whom 15 % stay 2 to 5 minutes, up to 23 in 10 minutes instead of up to 12 (one-time simulation).
- Where at least 3 Wi-Fi access points are heard at both ends of a window, they decide whether you moved. A train or a bus with several access points of its own therefore looks like one place, and a follower on it is found later. With the S3, a change of cell towers still counts as a move. With fewer access points, only the devices around you count, as before.
- Somebody can make the surroundings look unchanged by sending fixed addresses or access point names nearby. A follower is then not found. What you can notice is only silence: no follower and no trace of one, although you moved through busy, different places. With the S3, a move that changes the cell towers still counts as a change of surroundings.
- When many devices are flagged at once, the page shows the 20 most important and says how many there are. The log and the alerts take the most important first: 10 at once, then one every 6 s. Trackers and other devices take turns, because a tracker kind is easily faked. Followers that stopped being flagged before their turn are counted under "Event timeline".
- After a long time of following, a device that goes away and returns within about 20 minutes is shown on the page at once, but not logged or alerted a second time.
- Somebody who sends many made-up addresses (50 new ones a second) does not hide a follower that was already near you in two scenes of 45 s (same test). One that comes during such a flood can be missed.
- Tapping "Trust" on a device that has already left the table stores it as a fixed address, even if it changes.
- After a restart of the C6, one decoy of its own S3 may be counted once.
- Other Aether devices count your decoys as devices. Only your own C6 ignores them.

### How sure an alert is

"Likely" means that the device stayed through 3 moves. "Very likely" means twice as many, or a tag away from its owner. These are rules, not measured probabilities. "Getting closer" compares the signal with the one 45 to 90 s before, by 6 dB or more; a body in between changes it as much.

### Recording devices

- They are recognised by the maker's number in a Bluetooth advertisement or a Wi-Fi address, or by a network name. Each number was checked against the public lists (`tools/check_ids.py`). The number names the maker: it does not say that the device is recording, or that it is a camera at all. Meta's number also covers headsets.
- Anyone can send such a number, so an alert can be faked.
- A camera that sends nothing, or uses a radio module of another maker, is not seen. A camera that has joined a Wi-Fi network is mostly silent in the frames that this recognition reads; look for it under "Around you". Many plate readers use ordinary modules or only the mobile network.
- The page shows one line per maker, the one heard last. An alert comes once per maker, again when nothing of that maker was heard for 10 minutes.
- Your own camera or glasses count too.
- No such device was tested.

### Find it, make it ring

- "Find it" follows the signal strength only. Walls, bodies and reflections change it by 10 dB and more, so the light can speed up while you walk away.
- The device must keep its address. A phone changes it every few minutes; with the S3, Aether tries to follow it to the new one. A tag away from its owner keeps its address for about a day.
- During a search for a Wi-Fi device, the C6 stays on that device's channel about half of the time and hears less on the others (simulation, `test/decoys_wifi_test.c`).
- While a search runs, the light does not show alerts. Alerts by Wi-Fi or phone still go out.
- "Make it ring" knows three ways: the common format of the IETF draft, an older one of Apple's network, and the AirTag's own. The last two come from the AirGuard project. A tag refuses when its owner is near, and a tag whose speaker was removed stays silent.
- "The tag took the request" does not prove that it was heard.
- Aether uses a new random address for each connection. The Bluetooth scan stops for up to 15 s while it connects, and a paired phone is disconnected for about a minute.
- A fake tag cannot pair with Aether over this link: requests to pair are ignored (reading of the code, not tried).

### Around you

- The C6 hears 2.4 GHz only. A device that uses only 5 GHz is not on the list.
- A camera on a cable, one that records to a memory card, and one on the mobile network are not found. A camera that sends only when something moves may stay quiet.
- Aether listens on one 20 MHz channel at a time and changes it all the time. The KB are a sample of what was sent, not the total. Compare them only roughly.
- Data sent 40 MHz wide or in two streams at once cannot be decoded with this setup. A device that sends mostly this way shows fewer KB than it sent (reading of the documentation, not measured).
- The list does not say what a device is. A laptop or a television that sends much is near the top too.
- It has room for 48 devices, heard in the last 5 minutes. When it is full, a stronger device replaces the weakest. Somebody who sends many made-up addresses close to you can push real devices out.
- A phone that changes its address can be listed several times. Many Bluetooth devices send their name only when asked, and Aether does not ask: they are listed by address.
- Names come from the devices, and anyone can choose them.
- The receiver now also takes in data frames. Whether it loses management frames because of that in a busy place, and with them some of the jam and follower detection, was not measured.
- Nothing of this was tried on hardware.

### Cell towers

The S3 sees only LTE towers, on three bands for the chosen region. It does not see 2G, 3G or 5G.

It reads the tower number and area code only from cells that are 10 MHz wide and have two antenna ports. For all others the "area code" alarm can never come, and only frequency, PCI and strength are known.

In simulation (`test/lte_guard_test.c`): in a town, 2 hours of driving with no follower gave a false "following" tower in 1.7 % of trips and 0.12 false "strong" or "area code" alarms per trip. A tower that really followed was flagged in 298 of 300 trips, after 27 scans (about 80 minutes). Where few towers are heard, a following tower was flagged in only 20 of 300 two-hour trips and 246 of 300 four-hour trips.

What it misses:

- A tower that was on the air while you pressed "I'm safe", or at first start, stays trusted.
- A copy of a home tower with the same number (PCI), frequency and identity cannot be told apart from it.
- A copy no stronger than the towers around it raises nothing while you stay in one place.
- A tower that changes its whole identity at every scan cannot be followed.
- A false tower that appears within 4 scans after you moved, or is heard in one scan only, gets no "strong" or "area code" alarm. These two alarms are only raised while the place is stable, so also not for a tower switched on while you drive.
- A false tower on a frequency that nobody used at this place is not reported until the S3 has swept the whole range once since you arrived (at your stored home this wait does not apply). At a new place, one that was already on the air is taken as part of the place.
- At a new place, a restart accepts a false tower that is on the air.
- A home with only one stored tower can be confused with another place.
- If an attacker blocks every real tower after a first false one was reported, a second false tower whose identity cannot be read and that is not clearly stronger is usually not reported until the real towers are heard again.
- Away from home, a false tower that stays on the air for more than 6 hours after its alarm can hide a second one that is not clearly stronger. If it was flagged in the same scan as a stronger one, the alarm named only the stronger one, and it can do so after 1 hour.

When it raises a false alarm:

- A new or rebuilt real tower near home alarms once, and once after each restart until "I'm safe".
- Two real towers with the same number and frequency in earshot raise the area code alarm.
- A tower 15 dB above all others that changes its number or frequency is reported as strong.
- The same tower alarms at most once in 6 hours. So a false tower that leaves and returns within 6 hours is reported once. After a move that memory is gone, so a commuter gets the alarm for the same tower after each trip.
- Aether remembers the last 8 reported towers. An attacker who rotates more than 8 can make it alarm again and again.
- After a false tower was reported at home, a nearby place that shares several towers with home may raise a rare false area code alarm (at worst about one per 9 working days, one-time simulation).
- "I'm safe" within seconds after power-on at a new place may keep old towers in the stored list. A tower flagged less than 10 minutes after the list was last written is forgotten by a restart.

All tower timing assumes that the S3 needs 0.15 s per frequency step (not measured). At 0.3 s or more, the first sweep takes longer than 12 minutes and a full round about an hour or longer.

In the EU region the sweep of band 1 ends at 2170 MHz, where the band ends. A false tower between 2170 and 2200 MHz is not seen. 1805 to 1840 MHz is not looked at either.

### Jamming

A jam alarm needs two things: a loud or busy band, **and** Wi-Fi frames that stop arriving.

Not reported:

- a jammer that covers only part of the band, for example 20 MHz wide
- a jammer that leaves more than 1 frame in 10 readable
- a jammer of 802.15.4 only. Where 802.15.4 sensing is on, also a jammer that only the S3 sees
- a jammer that builds up slowly. Over 15 to 30 minutes it is mostly learned as normal (one-time simulation)
- a jammer that is already on when Aether starts: it is learned as normal
- a weak or uneven jammer: in Silent Sensor it is found when every 802.15.4 channel is at least 25 dB above its quiet level
- with 802.15.4 sensing off, a narrow signal that sweeps across the band. One pass in 1 ms is found within 60 s. One pass in 5 ms is not found by the S3 alone (one-time simulation)
- a weak jammer next to a strong router is hidden from the S3
- **while the web page is open**, any jammer. The page shows an alarm that was up when you opened it

False alarms are possible:

- In a place with hardly any Wi-Fi (fewer than 2 frames a second), loud energy alone counts. A microwave oven or another steady source can raise it.
- With one access point in range and constantly loud air for an hour, the frames can be missed by chance while an alert waits for its network: 67 of 10,000 runs (one-time simulation). With several Aether devices sharing the channels, one of them may hear too few frames for the usual rule, and the loud air alone then raised an alarm in 44 of 200 such hours (one-time simulation, the same before this version).
- With 802.15.4 sensing off, three busy routers on channels 1, 6 and 11, or one very busy wide (40 MHz) router close by, can look like a full band. The same applies when most 802.15.4 energy measurements fail. How likely this is depends on the S3's noise, which is not measured.

The S3's levels are not calibrated in dBm, and the thresholds for them are guesses until tried.

The Wi-Fi receiver hears one channel at a time. It changes the channel all the time, also with Wi-Fi decoys switched off, and is on 1, 6 and 11 most of the time. A short flood on another channel can be missed (simulation of the channel changes, `test/decoys_wifi_test.c`). Two units in swarm mode share a channel only part of the time, now also with decoys off, so a follower report from one can miss the other.

Switching jam detection off during an alarm sends no "ended" alert.

### Spectrum and drones

- No 5 GHz, 5.8 GHz or sub-GHz. A drone that uses only those, and sends no Remote ID on 2.4 GHz, is invisible.
- Every 3 s the S3 captures only a few thousandths of a second of the 2.4 GHz band. A short burst in between is missed.
- Outside 2.4 GHz it checks two spots, 2375 and 2505 MHz. A spot must be loud in three looks in a row, so a video signal there is reported after about 7 to 10 s, or up to about 15 s when a look is lost.
- Phones on LTE band 7, yours too, send from 2500 MHz up. Short uploads raise nothing. An upload that lasts longer than about 7 s, or bursts that happen to meet three looks in a row, can still raise a false drone alarm.
- A drone control link that hops (ELRS) is reported when three channels were each heard twice in a row, and the signals lie where ELRS has its channels: 0.4 MHz above a whole MHz. All numbers here come from a simulation with calculated signals (`test/vtx_core_test.c`), none from a real transmitter.
  - Strong links (25 dB above the noise in 1 MHz) are found in 95 % of runs within 40 s at 150 to 500 packets a second, 50 s at 100 and 79 s at 50.
  - Weak links (18 dB) take longer: 171 s at 500 packets a second, 95 s at 333, 43 to 46 s at 150 and 250, 56 s at 100, 82 s at 50. Below about 16 dB they are missed.
  - Under a phone call or a busy Bluetooth connection that is stronger than the link, it takes about 100 to 160 s.
  - A control link is always shown at 2440 MHz, the middle of the range the S3 looks at. It has no frequency of its own. It stays one entry, but when it is not heard for 2 minutes it is logged and alerted again: about 0.7 times an hour for a strong link at 50 packets a second, 7 times for a weak one at 500 (one-time simulation).
  - **Not found:** the fast ELRS modes that change channel every 2 to 4 ms (F1000, F500, D500, D250), and control links of other makers whose channels lie on whole MHz.
- Bluetooth and Zigbee hop or share channels too, but on whole MHz. Phone calls (also with 40 or 20 channels next to busy Wi-Fi), music, game controllers, Bluetooth Low Energy connections and three Zigbee networks raised a false drone alarm in at most 3 of 2,000 runs of 11 minutes each (same simulation). It allows the 150 kHz of frequency error that the Bluetooth specification permits. A device outside the specification can raise more. A Bluetooth Low Energy link at 2 Mbit/s whose frequency error stays near the edge of its tolerance (about 175 to 200 kHz, both crystals together) can still raise a control link alarm.
- Remote ID over Wi-Fi is read to the end of the frame, but only while the C6 is on the drone's channel.
- A wide video signal at medium strength (about -45 to -55 dBm on the S3's uncalibrated scale) can be missed when the S3's converter noise is high. That noise is not measured (one-time simulation).
- "Known drone name or maker" is a guess from the network name or address. A camera or gimbal of a drone maker can trigger it.

### Alerts over Wi-Fi

- Your network's name is something others can notice: Aether asks for it by name when it joins. It only tries after it has heard the network. For up to 60 s after you leave, the name may go out once more on one channel.
- A false access point with the same name makes Aether try to join. The password is not sent directly, but one try is enough to guess a short password at leisure. **Use a long password.**
- After a failed join Aether waits longer each time, up to 15 minutes. So a false network can delay the real one by that much. Too little memory delays an alert in the same way.
- With `http` instead of `https`, everyone on that network can read the alert. Certificate dates are not checked. Servers with rare certificate authorities fail.
- Up to 8 alerts wait. An alert is given up after 5 failed sends. A restart loses them.
- A jammer switched on and off on purpose can cause up to about 320 messages an hour (one-time simulation; the code allows at most 600). That can use up the daily allowance of a free alert service.
- Open and hidden networks are not supported. An iPhone hotspot stops announcing its name a while after its settings page is closed.

### Phone companion over Bluetooth

Off by default. **Its pairing security has had no independent review.**

- With the companion on and a phone paired, Aether sends a connectable Bluetooth advertisement once a second. It has no name and its address changes every 10 to 15 minutes, but it is still noticeable: an advertisement holding only flags is unusual, its interval is exactly regular, and it comes from the same place as the decoys.
- During the 5 minutes of pairing mode it carries the name "Aether" and the service ID.
- A newly paired phone also gets the kept alerts (up to 4) from before.
- Aether keeps 4 alerts for the phones. When more come, the oldest of the kind with the most entries is dropped, so a phone that was away can miss some.
- An alert counts as delivered when the radio accepted it. It can be lost if the link dies at that moment. The newest one can still be read.
- A notification is cut short unless the app asks for larger messages.
- Reconnecting without the name, above all on iPhone, was not tried.
- Anyone who can open the web page can see the PIN.

### Web page

- The C6 does not sense while the page is open.
- Anyone who knows the page's Wi-Fi password can change every setting and install other firmware. Firmware is not signed. Use a long password.
- Somebody who has the device in hand can read the stored passwords over USB, and can flash other firmware. The flash memory is not encrypted.
- A stored password that Wi-Fi refuses opens the access point without one, with a warning on the page.
- A device that sends its request very slowly can keep the page busy.
- Browsers that hide where a request comes from (some privacy settings) are refused when saving.

### Records

- The event list holds 40 entries, of which drones, false access points and recording devices at most 8 each. For those three, more than 4 in a short time are dropped (then one per 2 minutes) and counted.
- There is no clock. Times come from your phone when you open the page. A jam that starts within a minute of an earlier one gets the later time of writing.
- Without a restart, the uptime and the clock on the page jump back after 45 to 50 days (event times after 45, the uptime after 49.7).
- A walk recording starts without the device's history, and repeated sightings are thinned. A replay can judge a borderline case differently from the device.
- A replay shows only the links between changing addresses that the device made on the walk. Other link thresholds cannot be tried in a replay.
- Follower detection holds 384 devices. When it is full it first forgets those that were never close, then those heard longest ago. When too many close ones are around within a few seconds, those that have just left included, it may miss a follower. `tools/replay.sh` says when a recording had such a moment. From there on the replay and the device can differ: the replay can also raise a follower that the device had lost.
- A recording holds scrambled device addresses and **real cell tower numbers**, also the towers of the place where you last pressed I'm safe, usually your home. Crystal offsets are stored in clear and can partly identify a device across recordings. Event files and packet captures hold network names and addresses. Keep them private.

## What makes you recognisable

- Silent Sensor, companion off, alerts off: Aether sends nothing on its own.
- The web page: a Wi-Fi network with "Aether" in its name. You can change the name.
- The companion and the Wi-Fi alerts: see above.
- Decoys (other postures) are meant to look like many devices. They come from one spot, and the S3 sends its own at a regular pace. An observer with good equipment can likely tell that something is making them.

## What no software can fix

- A device that sends nothing cannot be heard.
- A tracker that reports over the mobile network is invisible: Aether listens to towers, not to phones talking to them.
- One small antenna gives no direction and no distance. Signal strength changes with walls and bodies.
- One receiver cannot be on all frequencies at once. What is sent while it looks elsewhere is gone.
- A copy that is exact in everything a receiver can measure is indistinguishable from the original.
- A transmitter strong enough can always drown a small receiver.
- Somebody who knows how Aether decides can stay below its thresholds. A quiet device is not proof that you are safe. If you think you are being followed, ask people who can help, such as the police or a victim support service.
