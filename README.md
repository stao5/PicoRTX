# distributed-pico

## ECE 4760 Final Project: PicoRTX

Project demonstrating distributed computing of ray tracing workloads on RPi Pico 2 W. 

"Host" contains code for the host Pico, which assembles the computations of each worker Pico and displays it to an HDMI screen with 240x320x24 bit resolution. 

"Worker" contains code for the 4 worker Picos, which performs the ray tracing computations of a subset of the rows for each frame.