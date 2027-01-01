"""Focused, short-lived numeric entry for the Ground PC. No global key hooks."""
import os
import re
import sys
import tkinter as tk
from tkinter import ttk


def main(name, current):
    parent = os.getppid()
    window = tk.Tk()
    window.title('Njord · Mission Control')
    window.attributes('-topmost', True)
    window.resizable(False, False)
    body = ttk.Frame(window, padding=22)
    body.pack()
    ttk.Label(body, text=name, font=('monospace', 16)).pack(anchor='w')
    value = tk.StringVar(value=current)
    valid = window.register(lambda s: bool(re.fullmatch(r'[0-9]{0,3}(?:[.][0-9]{0,5})?', s)))
    entry = ttk.Entry(body, textvariable=value, font=('monospace', 24), width=15,
                      validate='key', validatecommand=(valid, '%P'))
    entry.pack(pady=12)
    ttk.Label(body, text='Enter で MR に戻る    Esc で取消').pack()
    entry.selection_range(0, 'end')
    entry.icursor('end')
    window.after(100, entry.focus_force)

    def preview(*_):
        if os.getppid() != parent:
            window.destroy()
            return
        print(value.get(), flush=True)

    def finish(_):
        if value.get() not in ('', '.'):
            print('=' + value.get(), flush=True)
            window.destroy()

    value.trace_add('write', preview)
    window.bind('<Return>', finish)
    window.bind('<KP_Enter>', finish)
    window.bind('<Escape>', lambda _: window.destroy())
    window.after(60000, window.destroy)
    window.mainloop()


if __name__ == '__main__':
    main(*sys.argv[1:])
