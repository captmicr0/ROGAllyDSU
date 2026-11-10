"""GUI entry point for PyInstaller --windowed, with Windows spawn support."""
import multiprocessing

if __name__ == '__main__':
    multiprocessing.freeze_support()
    from ally_gui import main
    main()
