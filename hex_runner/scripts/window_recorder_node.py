#!/usr/bin/env python3
"""Service-controlled recording of the Isaac Gym and rqt X11 windows."""

import rospy
from std_srvs.srv import SetBool, SetBoolResponse

from hex_runner.window_recording import WindowRecorder, recording_directory


def main():
    rospy.init_node('hex_window_recorder')
    directory = recording_directory(rospy.get_param('~runner_config'),
                                    rospy.get_param('~data_root', ''),
                                    rospy.get_param('~recording_dir', ''))
    recorder = WindowRecorder(directory, fps=rospy.get_param('~fps', 25),
                              encoding_threads=rospy.get_param('~encoding_threads', 0),
                              viewer_video_size=rospy.get_param('~viewer_video_size', ''),
                              camera_video_size=rospy.get_param('~camera_video_size', ''),
                              log_error=rospy.logerr)
    rospy.on_shutdown(recorder.close)

    def set_recording(request):
        window_ids = (rospy.get_param('~viewer_window_id', ''),
                      rospy.get_param('~camera_window_id', '')) if request.data else None
        success, message = recorder.set_recording(request.data, window_ids=window_ids)
        if success:
            rospy.loginfo('window recording: %s', message)
        return SetBoolResponse(success=success, message=message)

    service = rospy.Service('/hex/video_recording/set', SetBool, set_recording)
    rospy.loginfo('Window recorder ready: %s; output=%s; target_fps=%g; encoding_threads=%d (0=auto)',
                  service.resolved_name, directory, recorder.fps, recorder.encoding_threads)
    try:
        rospy.spin()
    finally:
        recorder.close()


if __name__ == '__main__':
    main()
