# Not-Dumb Robot: what works right now, in plain English

A recap of where the project stands, written for someone who has not read the code.

## The short version

You can type a sentence to the robot and it does the thing. That works end to end in the simulator.

The robot is not smart in a chatbot way. It has a small list of things it is allowed to do, like go to the kitchen, or look at what is on the table. A model called Laya reads your sentence and picks one thing off that list. It is not allowed to invent a new thing. If your sentence is confusing, it asks you to say it again instead of guessing.

That is on purpose. A robot that cannot invent an action cannot invent a wrong one.

## What works

1. You can talk to it. `./sim/ask.sh "what's on the table"` drives the robot, takes a picture, and answers.
2. Going places works. It drove to the kitchen for real in about 91 seconds and saw four objects there.
3. Looking around works. Every stop is also a photo. The robot checks the photo against a list of what should be there.
4. Picking things up works now. The newest change added a gripper handler and made objects in the scene heavy enough to lift. Before that, the objects were impossible to grab.
5. Talking and listening work. Whisper turns your speech into text. Piper turns the reply back into speech.
6. The tests pass: 221 passed, 4 skipped.

## What does not work

1. It gets one sentence in four wrong. Out of 94 test sentences it picked the right action 73.4% of the time. Most mistakes are it asking you to repeat, not it doing the wrong thing. That is the safer kind of mistake.
2. Telling "look around" apart from "just drive there" is only 70.8% correct. It rarely swaps them. It usually gives up instead.
3. Its eyes are simple. It matches colours, not shapes. On the kitchen table the cup, the fork and the plate are all grey, so it cannot tell them apart and reports them as "one of these three".
4. The demo's eyes are still colour, not YOLO. A YOLO model is installed and was trained for the first time on 2026-12-31 (60 rounds, fits 76 pictures). It now names the grey cup, fork and plate separately, where colour can only say "one of these three". But it is switched off by default, it only runs on the PC (not inside the robot's container), and it got the couch dog wrong once. So nothing in the demo uses it yet. The free off-the-shelf version is useless here: it calls the apple a sports ball.
5. One document is out of date. `Docs/Technical-Report.md` still says picking things up is not wired in. That stopped being true in the newest change.
6. It has never run on real hardware. Everything so far is in the simulation.

## What to do next

In order of how much it helps:

1. Fix the out-of-date document. Two sections describe a problem that no longer exists.
2. Make the trained vision model the default. It exists now and names the grey objects; it needs to run where the robot runs and to stop getting the dog wrong.
3. Get the accuracy above 73.4%. Someone already raised it from 54% to 73% just by rewording how the actions are described. There is room to do that again.
4. Run it on the actual robot. Nothing has been tested on hardware.

## Words used above

- **Laya**: a model that picks one answer from a short list. It does not write sentences.
- **Qwen**: a separate model that writes the sentences back to you.
- **Whisper**: turns speech into text.
- **Piper**: turns text into speech.
- **YOLO**: a model that finds objects in pictures.
- **Waypoint**: a named parking spot for the robot, like "in front of the kitchen table".
- **Kitchen vs dining table**: the dining table is furniture inside the kitchen, not a room. The parking spot is named `kitchen`, so saying "dining room" does not pick a place.
