import os, re, signal, subprocess, tempfile, time

def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '178'
    with tempfile.TemporaryFile(mode='w+') as log:
        child=subprocess.Popen(['ros2','launch','f1tenth_manual','manual.launch.py','stage:=dry-run','gamepad:=false'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            deadline=time.monotonic()+10
            pid=None
            while time.monotonic()<deadline:
                log.seek(0)
                match=re.search(r'joy_control_node_exe-\d+\]: process started with pid \[(\d+)\]',log.read())
                if match:
                    pid=int(match.group(1));break
                time.sleep(.1)
            assert pid, 'controller did not start'
            os.kill(pid,signal.SIGTERM)
            child.wait(timeout=7)
            print('PASS: controller exit shuts down entire launch; systemd can restart disarmed')
        finally:
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                child.wait(timeout=7)


if __name__ == "__main__":
    main()
