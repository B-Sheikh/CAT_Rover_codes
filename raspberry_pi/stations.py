"""Explicit operator completion of excavation/unloading; no actuator assumptions."""
import queue
import threading


class StationConfirmation:
    def __init__(self):
        self.results=queue.Queue()
        self.pending=None

    def request(self,index,name):
        if self.pending is not None:
            return
        self.pending=index
        def wait_for_operator():
            try:
                answer=input(f'Arrived at {name}. Rover stopped. Complete work, clear the rover, then type CONTINUE: ')
                self.results.put((index,answer.strip().upper()=='CONTINUE'))
            except EOFError:
                self.results.put((index,False))
        threading.Thread(target=wait_for_operator,daemon=True).start()

    def poll(self,index):
        try:
            received,ok=self.results.get_nowait()
        except queue.Empty:
            return False
        self.pending=None
        if not ok:
            raise RuntimeError('Station continuation not confirmed; leaving rover stopped')
        return received==index
