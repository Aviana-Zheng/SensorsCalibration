

docker run --privileged --rm -it --network host  --gpus all  -e DISPLAY -e TERM   -e QT_X11_NO_MITSHM=1   -e XAUTHORITY=/tmp/.dockerzszmp094.xauth -v /tmp/.dockerzszmp094.xauth:/tmp/.dockerzszmp094.xauth   -v /tmp/.X11-unix:/tmp/.X11-unix   -v /etc/localtime:/etc/localtime:ro -v ${PWD}:/share scllovewkf/opencalib:latest /bin/bash  -c "cd /share;  /bin/bash;"

docker run --rm -it --gpus all --network host --privileged  -e DISPLAY -e TERM   -e QT_X11_NO_MITSHM=1   -e XAUTHORITY=/tmp/.dockerog1e0jsy.xauth -v /tmp/.dockerog1e0jsy.xauth:/tmp/.dockerog1e0jsy.xauth   -v /tmp/.X11-unix:/tmp/.X11-unix   -v /etc/localtime:/etc/localtime:ro -v ${PWD}:/share scllovewkf/opencalib:latest /bin/bash
