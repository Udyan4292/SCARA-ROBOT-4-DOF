class PositionManager:
    def __init__(self):
        self.items = []
    def add(self, j1, j2, z):
        self.items.append((float(j1), float(j2), float(z)))
