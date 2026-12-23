#!/bin/zsh
# Record the lane camera to ~/lanecam/drive_<date>.mkv. Ctrl+C stops it.
set -e
cam=(/dev/v4l/by-id/*1080P_Pro_Stream*index0)
v4l2-ctl -d $cam[1] -c focus_automatic_continuous=0
v4l2-ctl -d $cam[1] -c focus_absolute=0,exposure_dynamic_framerate=0
exec systemd-inhibit --what=idle --who=lanecam --why=recording ffmpeg -hide_banner -use_wallclock_as_timestamps 1 -f v4l2 -input_format mjpeg -framerate 30 -video_size 1280x720 -i $cam[1] -c copy ~/lanecam/drive_$(date +%Y-%m-%d_%H-%M-%S).mkv
