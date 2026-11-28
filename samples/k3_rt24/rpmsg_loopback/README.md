# rpmsg loopback (Spike, no board)

Runs `samples/k3_rt24/rpmsg_echo/src/main.c` unchanged on the Spike model of the RT24
image, together with `fake_linux.c`, which plays the part of the Linux k3-rproc +
virtio_rpmsg_bus host in the same image: it writes vring addresses into the resource
table (as Linux does when it allocates vdev0vring0/1), initialises the rpmsg virtio
*driver* role with a buffer pool in the vdev0buffer region, sets DRIVER_OK, receives the
name-service announcement, and sends 16 messages to the announced endpoint, checking
each echo. Doorbells are direct calls instead of mailbox4.

What this checks: the resource table layout and placement, the rt24_rpmsg glue (vdev
creation, wait for DRIVER_OK, vring setup from table addresses, NS announcement,
notification thread) and the echo service, on the hart-1 image layout. What it does not
check: the K3 mailbox, Linux's actual behaviour (attach, kick-time table sync), cache
coherence between AP and RT24, and anything about the real RT24 core.

    scripts/build_k3_rt24.sh samples/k3_rt24/rpmsg_loopback k3_rt24/k3_rt24/spike <bdir>
    spike --isa=rv64imafdc_zicsr_zifencei --hartids=1 -p1 \
          -m0xc0860000:0x20000,0x100800000:0x600000 <bdir>/zephyr/zephyr.elf
