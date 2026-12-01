#!/usr/bin/env python3
"""Tkinter front-end for the fetch task: pick a shape, then a colour, and the
BT orchestrator's fetch_item_task action does the rest.

Threading: actionlib callbacks run on rospy threads, so they never touch Tk
widgets - they push events onto a queue that the Tk main thread drains via
root.after(). No rospy.spin() (it would block Tk's mainloop).
"""
import queue
import tkinter as tk

import actionlib
import rospy
from husky_task_actions.msg import FetchItemTaskAction, FetchItemTaskGoal

# (shape, colour) -> item_id understood by the orchestrator. One bottle +
# one glass per table, each table its own colour (see big_room.world /
# task_capability_server.py's TABLES/ITEMS).
AVAILABLE_ITEMS = {
    ('bottle', 'red'): 'bottle_red',
    ('glass', 'red'): 'glass_red',
    ('bottle', 'green'): 'bottle_green',
    ('glass', 'green'): 'glass_green',
    ('bottle', 'blue'): 'bottle_blue',
    ('glass', 'blue'): 'glass_blue',
}
SHAPES = ['bottle', 'glass']
COLOURS = ['red', 'green', 'blue']
COLOUR_HEX = {'red': '#d9534f', 'green': '#5cb85c', 'blue': '#428bca'}


class TaskGui:
    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()
        self.shape = None
        self.busy = False

        root.title('Husky fetch controller')
        root.geometry('420x360')

        tk.Label(root, text='1. What?', font=('Arial', 12, 'bold')).pack(pady=(12, 2))
        shape_row = tk.Frame(root)
        shape_row.pack()
        self.shape_buttons = {}
        for s in SHAPES:
            b = tk.Button(shape_row, text=s.capitalize(), width=12, height=2,
                          command=lambda s=s: self.pick_shape(s))
            b.pack(side=tk.LEFT, padx=6)
            self.shape_buttons[s] = b

        tk.Label(root, text='2. Which colour?', font=('Arial', 12, 'bold')).pack(pady=(14, 2))
        colour_row = tk.Frame(root)
        colour_row.pack()
        self.colour_buttons = {}
        for c in COLOURS:
            b = tk.Button(colour_row, text=c.capitalize(), width=9, height=2, bg=COLOUR_HEX[c],
                          state=tk.DISABLED, command=lambda c=c: self.pick_colour(c))
            b.pack(side=tk.LEFT, padx=6)
            self.colour_buttons[c] = b

        self.status = tk.Label(root, text='Pick an item.', font=('Arial', 11), wraplength=380)
        self.status.pack(pady=(18, 4))
        self.phase = tk.Label(root, text='', font=('Arial', 10), fg='#555555')
        self.phase.pack()
        self.cancel_btn = tk.Button(root, text='Cancel task', state=tk.DISABLED, command=self.cancel)
        self.cancel_btn.pack(pady=10)

        self.client = actionlib.SimpleActionClient('fetch_item_task', FetchItemTaskAction)
        self.connected = False
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        root.after(100, self.poll_events)
        root.after(200, self.check_server)

    def check_server(self):
        if self.client.wait_for_server(rospy.Duration(0.01)):
            self.connected = True
            self.status.config(text='Connected. Pick an item.')
            return
        self.status.config(text='Waiting for the BT orchestrator (fetch_item_task)...')
        self.root.after(500, self.check_server)

    def pick_shape(self, shape):
        if self.busy:
            return
        self.shape = shape
        for s, b in self.shape_buttons.items():
            b.config(relief=tk.SUNKEN if s == shape else tk.RAISED)
        for c, b in self.colour_buttons.items():
            available = (shape, c) in AVAILABLE_ITEMS
            b.config(state=tk.NORMAL if available else tk.DISABLED)
        self.status.config(text='Now pick a colour.')

    def pick_colour(self, colour):
        if self.busy or not self.connected or self.shape is None:
            return
        item_id = AVAILABLE_ITEMS.get((self.shape, colour))
        if item_id is None:
            return
        self.set_busy(True)
        self.status.config(text='Fetching the %s %s...' % (colour, self.shape))
        self.phase.config(text='')
        self.client.send_goal(
            FetchItemTaskGoal(item_id=item_id),
            done_cb=lambda st, res: self.events.put(('done', st, res)),
            feedback_cb=lambda fb: self.events.put(('feedback', fb.current_phase)))

    def cancel(self):
        if self.busy:
            self.client.cancel_goal()
            self.status.config(text='Cancelling...')

    def set_busy(self, busy):
        self.busy = busy
        self.cancel_btn.config(state=tk.NORMAL if busy else tk.DISABLED)
        state = tk.DISABLED if busy else tk.NORMAL
        for b in self.shape_buttons.values():
            b.config(state=state)
        for c, b in self.colour_buttons.items():
            ok = (not busy) and self.shape is not None and (self.shape, c) in AVAILABLE_ITEMS
            b.config(state=tk.NORMAL if ok else tk.DISABLED)

    def poll_events(self):
        try:
            while True:
                ev = self.events.get_nowait()
                if ev[0] == 'feedback':
                    self.phase.config(text='Current step: %s' % ev[1])
                elif ev[0] == 'done':
                    _, state, result = ev
                    ok = result is not None and result.success
                    msg = result.message if result is not None else 'no result'
                    self.status.config(text=('Done: %s' if ok else 'Failed: %s') % msg,
                                       fg='#2e7d32' if ok else '#c62828')
                    self.phase.config(text='')
                    self.set_busy(False)
        except queue.Empty:
            pass
        self.root.after(100, self.poll_events)

    def on_close(self):
        if self.busy:
            self.client.cancel_goal()
        self.root.destroy()


def main():
    rospy.init_node('task_gui', anonymous=True, disable_signals=True)
    root = tk.Tk()
    TaskGui(root)
    root.mainloop()


if __name__ == '__main__':
    main()
