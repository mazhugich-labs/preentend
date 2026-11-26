"""Transactional scan session and accumulated-cloud management."""
import uuid
import numpy as np
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2

class SessionOperations:
    def make_cloud(self, additions, accumulate):
        arrays = (self.accumulated if accumulate else []) + list(additions)
        if not arrays:
            raise RuntimeError('Scan contained no points')
        combined = np.concatenate(arrays, axis=0)
        if not len(combined):
            raise RuntimeError('Scan contained no finite points')
        header = Header(frame_id=self.frame, stamp=self.get_clock().now().to_msg())
        cloud = point_cloud2.create_cloud_xyz32(header, combined.tolist())
        if accumulate:
            self.accumulated = [combined]
        return cloud

    def start_session(self, _request, response):
        if not self.busy.acquire(blocking=False):
            response.message = 'Perception is busy'
            return response
        try:
            if self.session_id is not None:
                raise RuntimeError('A scan session is already active')
            self.session_id = str(uuid.uuid4())
            self.session_points = {}
            self.settled_viewpoint = None
            self.settled_time = None
            response.session_id = self.session_id
            response.success = True
            response.message = 'Scan session started'
        except Exception as exc:
            response.message = str(exc)
        finally:
            self.busy.release()
        return response

    def finalize_session(self, request, response):
        if not self.busy.acquire(blocking=False):
            response.message = 'Perception is busy'
            return response
        try:
            self.check_session(request.session_id)
            missing = [name for name in self.pose_names if name not in self.session_points]
            if missing:
                raise RuntimeError('Missing viewpoints: ' + ', '.join(missing))
            response.cloud = self.make_cloud(self.session_points.values(), request.accumulate)
            self.scan_publisher.publish(response.cloud)
            response.success = True
            response.message = 'Scan finalized and published on scan/points'
            self.session_id = None
            self.session_points = {}
            self.settled_viewpoint = None
            self.settled_time = None
        except Exception as exc:
            response.message = str(exc)
        finally:
            self.busy.release()
        return response

    def discard_session(self, request, response):
        if not self.busy.acquire(blocking=False):
            response.message = 'Perception is busy'
            return response
        try:
            self.check_session(request.session_id)
            self.session_id = None
            self.session_points = {}
            self.settled_viewpoint = None
            self.settled_time = None
            response.success = True
            response.message = 'Scan session discarded'
        except Exception as exc:
            response.message = str(exc)
        finally:
            self.busy.release()
        return response

    def check_session(self, session_id):
        if not session_id or session_id != self.session_id:
            raise RuntimeError('Unknown or inactive scan session')

