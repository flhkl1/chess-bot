Subject: Question about your SO-101 chess datasets (UC Berkeley student project)

Hi,

I'm a student at UC Berkeley building on your SO-101 chess work for a course project. We want to make the system robust to the board being moved, by detecting the board pose and feeding it to the IK phases and the square crops.

A few quick questions, if you have a minute:
1. Do the episodes record the game moves (or the board state), so piece-type labels per square can be recovered from them?
2. Are the phase boundaries (hover / pick / place) labeled in the data, or derived at runtime?
3. Is the code for the phase logic and the offline fingertip-error eval available, or could you share it?
4. Anything you'd do differently about the camera placement?

Happy to share our results and code back.

Thanks,
Jack Yang
