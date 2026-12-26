# BEV camera

[← Documentation](README.md)

The web console's [BEV tab](runtime-options.md#bev-tab) can draw the road and
its surroundings from the camera's own images instead of a dark ground plane.
The **Camera** button turns it on, and the **Chase** view is the one it is made
for.

It uses no neural network and no 3D reconstruction. A camera placed 10 m behind
the car stands where our camera was about a second ago, so the image taken there
already shows the scene from that place. Near the car it is laid on the road.
From the lead on it stands upright, as the photo it is.

From the ring slot to the browser:

```mermaid
flowchart TB
    ring["frame ring<br>1280x720 NV12"] --> streamd["streamd<br>hardware JPEG, 10 Hz"]
    streamd -- cameraJpeg --> web["web console<br>/api/bev/camera"]
    imud["imud<br>gyro, 100 Hz"] -- imu --> web
    web -- "Wi-Fi: images" --> store["page: last 20 images<br>one per 0.75 m"]
    web -- "Wi-Fi: gyro" --> odo["page: car motion<br>place and tilt"]
    state["ModelState, ControlState<br>/api/bev/stream"] --> odo
    odo --> store
    store --> draw["page: road, standing<br>photo and lead"]
    web -- "request, every 1 s" --> streamd
    classDef pixel fill:#e7f5f4,stroke:#1f9e9a,color:#1f2328
    classDef compute fill:#ebf3fe,stroke:#2f81f7,color:#1f2328
    classDef proc fill:#f6f8fa,stroke:#8b949e,color:#1f2328
    class ring pixel
    class odo,store,draw compute
    class streamd,imud,web,state proc
```

## What the board does

- **Only while someone watches.** The page's stream makes the web console write
  the time to `/dev/shm/edgepilot_camera_stream_request` every second.
  `streamd` opens the encoder on the first request and closes it 3 s after the
  last one.
- **The model's frame.** `streamd` follows `edgepilot_record_frame`, the frame
  `modeld` used, so each image has a `ModelState` with the same capture time.
- **No IVPS.** All [four queue pairs](runtime.md#four-queue-pairs-per-board) are
  taken, so the JPEG encoder reads the ring slot itself, at full size.
- **Size.** At quality 80 an image is 100-160 kB, so 10 Hz takes
  8-13 Mbit/s.
- **A slow link gets fewer images, not late ones.** The web console sends the
  newest image and skips the ones made meanwhile. For that it lets the kernel
  hold only 64 kB of unsent data per connection (`UNSENT_LIMIT_BYTES`); without
  the limit about 1 MB, six images, piled up there.
- **Every gyro sample goes along.** `imud` publishes 100 ms of samples at a
  time, 6.6 kB/s in all. The web console keeps the batches that come while an
  image is on its way and sends them first.
- **JPEG, not H.264.** Browsers offer their video decoder (WebCodecs) only to
  `https` pages, and the console is plain `http`.

## What the page does

- **Where each image was taken** (`bev_odometry.js`). The page adds up speed and
  the car's turning over the capture times. The gyro gives the turning; without
  it the model's yaw rate does. A gap over 1 s starts over, and drops the images
  kept so far.
- **The car's nodding is taken out** (`bev_attitude.js`). The camera nods and
  sways with the car, and a view from behind would shake with it. Each image is
  turned back by the tilt at the moment it was taken.
  - **Hills are not nodding.** Where a slope starts or ends the whole car turns
    with the road, by 1-2.4 degrees. Taking that for nodding tipped the images
    the wrong way. So the page collects the road's bends that the model sees
    ahead (`RoadMap` in `bev_road.js`), and takes them off the gyro's turning
    when the car gets there.
  - What is left over about 2.5 s is taken as the road itself.
  - In sharp turns less is taken out, since the road's tilt changes fast there.
  - Without a gyro the tilt comes from the model: the slope of its road, less
    that of the collected one, and its roll rate. That is the case in a
    [rehearsal](rehearsal.md).
- **What the images are laid on** (`bev_camera.js`). Between the road edges it
  is the road at the [model's height](runtime-options.md#bev-tab). Outside them
  the surface curves up like a bowl.
- **The standing photo** (`standing` in `bev_gl.js`). From the lead on, or from
  15 m if it is further or there is none, the image is not laid out but stands
  upright at that distance.
  - How far away the other cars, signs and houses are is not known. Laid on the
    road they stretch to many times their height, and on a hill they tear. In
    the photo they look as they did.
  - The lines, the path and the labels past that distance are pulled onto the
    photo the same way, so they stay on the paint in it.
  - The photo stands still in the view when the next image takes over.
- **Which image paints it.** One image, the one taken where the view stands,
  paints nearly everything. Others fill only what it did not see, such as the
  road beside and behind the car. One image keeps the other cars in one piece.
- **The ego lane** mixes, at each spot, several images that had it about 8.5 m
  ahead of the camera. That is sharp, and thins out raindrops and reflections on
  the bonnet.
- **The lead**, up to 45 m, is put where it is now. The photo shows it where it
  was, and larger than the view should.
  - The part the old, larger lead covered is filled from another image, and the
    lead itself comes from the newest one.
  - Both are laid so that the lead in them stands where it is now, as large as
    a thing at that distance looks in the photo. A late image moves the lead no
    more than a prompt one.
  - While driving, the filling image is nearly the newest. Close behind a
    stopped car it is one from the approach, which saw what the car now hides.
  - The model gives only the lead's place. Its width and roof come from its
    images, laid over each other until the background blurs (`bev_lead.js`).
- **From high up** (Behind, Top) nothing upright fits, so only the flat road is
  painted, from the newest image, and it fades out from 32 to 58 m.
- **Without a fresh image from where the view stands** the nearest one is used
  as if taken there. Below about 18 km/h the image from that place is older than
  2 s; at a stop the newest takes over. On a slow link at speed it has not come
  yet.
- **The ego car stands in the scene** (`bev_ego_paint.js`). Its paint and glass
  reflect the newest image, it shades the road under and beside it, and in the
  dark its head and tail lamps are on. The page tells the dark from the top of
  the image; it does not read the car's light switch. The camera and the
  windscreen lift the blacks of an image and hold back its highlights, so the
  car's black is as light as the darkest 1 % of the image, and what it reflects
  goes through the same curve.
- **Without images** for 3 s the page goes back to the plain BEV.

## What it does not show rightly

- **Cars beside you are late.** They stand where they were when the image was
  taken. The `CAM` chip gives that age, about 1 s at 40 km/h.
- **At a stop the surroundings are up to 10 m off.** The newest image is drawn
  as if taken from the view, so a crossing or a car beside you appears that
  much further back. The lead and the lane lines are in place.
- **A car close beside the lead can show twice**: once in the photo, once in the
  image that fills in round the lead.
- **The lead's brake lights** are as old as the image. The `BRAKE` tag is not.
- **Cars and posts nearer than the photo** look taller than they are, or lean.
  They are laid on the road and its bowl. With no lead that is up to 15 m ahead.
- **From high up, vehicles smear** along the road away from the camera.
- **Just after switching on,** the area beside and behind the car stays dark
  until the car has driven about 10 m.
- **Drops and wipers** on the windscreen are painted on the road.
- **What the ego car reflects** is the view ahead, mirrored round to its sides
  and back, because the camera sees nothing else.

The path, lines, labels and cards are drawn over the images as in the plain BEV.

## Status

Checked on 2026-12-26 on the board at a desk, before the gyro was sent along:

| Board, two CPU cores | No viewer | One viewer |
| --- | --- | --- |
| CPU, all processes | 21.8 % | 26.2 % |
| `streamd`, of one core | 0.1 % | 1.4 % |
| web console, of one core | 0.7 % | 3.3 % |
| `modeld` run time, median | 14.8 ms | 15.0 ms |

- The JPEG encoder opens beside `recordd`'s H.264 encoder. In a
  [rehearsal](rehearsal.md) that also recorded, 10 images a second went out, and
  neither the model nor the recorder dropped a frame.
- **Bluetooth takes Wi-Fi time.** While the board looks for an ELM327 that is
  not there ([The ELM327 link](board-setup.md#the-elm327-link)), images come
  late. The OBD switch on the Device settings tab stops the search:

| No ELM327 around | OBD on | OBD off |
| --- | --- | --- |
| Images a second | 8.7 | 10.0 |
| Extra delay, median | 222 ms | 10 ms |
| Extra delay, longest in 30 s | 876 ms | 58 ms |

On a computer, twelve stretches of recorded drives were replayed (tunnel, city,
rain, bumps, a tight ramp, a jam, four hills, motorway by day and by night),
from the Chase view and from 4.3 m up, with images up to 1 s late. How much the
far scenery jumps up and down from frame to frame, in a view 1230 px high:

| Stretch | Shaken with the car | Gyro | Model only |
| --- | --- | --- | --- |
| Bumpy street | 6.9 px | 1.4 px | 3.5 px |
| City | 4.7 px | 1.0 px | 2.8 px |
| Tunnel, close lead | 3.1 px | 0.9 px | 1.9 px |

On 16 minutes of the 2026-12-13 drive the collected bends match the gyro's slow
turning with a correlation of 0.87-0.93.

**The gyro on the board.** With `imud` running, 102 samples a second reached the
page and none were lost. Each of 159 images found the samples of its own moment
already there. It takes the web console about 1% of one core per viewer. In a
rehearsal of a hilly drive with the recorded gyro played in, 10 images a second
arrived, the model missed no frame, and a computer drew the page at 120 frames a
second, as fast as its screen.

Not checked yet: the car's Wi-Fi while driving, and the drawing speed on a
phone.

## Related

- [Runtime options](runtime-options.md#bev-tab): the rest of the BEV tab
- [Runtime](runtime.md#streamd): `streamd` among the processes
- [Recording](recording.md): the H.264 video, which this does not touch
