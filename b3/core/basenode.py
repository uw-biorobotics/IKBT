import b3
import uuid


__all__ = ['BaseNode']

class BaseNode(object):
    category = None
    title = None
    description = None

    def __init__(self):
        self.id = str(uuid.uuid1())
        self.title = self.title or self.__class__.__name__
        self.description = self.description or ''
        self.parameters = {}
        self.properties = {}
        # custom members for learning
        self.Name = "--unnamed--"
        self.TEST = "TESTING"
        self.BHdebug = 0
        self.N_leaf_ticks = 0       # only increment if a leaf
        self.N_ticks_all = 0        # number of ticks
        self.N_ticks = 0            # 
        self.N_success = 0
        self.state = 0
        self.N_tik2 = [0, 0, 0, 0]  # number of ticks on each state
        self.N_suc2 = [0, 0, 0, 0]  # prob success conditioned on state
        self.Ps = 0.0               # basic P(success)
        self.P_selector = 0.0       # probability selected by selector S02
        self.Cost = 0               # Cost of ticking this leaf (INT!)
        self.Utility = 0.0	        # U = P/C
        self.Utility_Mode = "RATIO"
   
        self.Tree = {}

    @property
    def name(self):
        return self.__class__.__name__

    def _execute(self, tick):
        self._enter(tick)
        if (not tick.blackboard.get('is_open', tick.tree.id, self.id)):
            self._open(tick)

        status = self._tick(tick)

        if (status != b3.RUNNING):
            self._close(tick)

        self._exit(tick)

        return status

    def _enter(self, tick):
        tick._enter_node(self)
        self.enter(tick)

    def _open(self, tick):
        tick._open_node(self)
        tick.blackboard.set('is_open', True, tick.tree.id, self.id)
        self.open(tick)

    def _tick(self, tick):
        tick._tick_node(self)
        #self.N_ticks += 1   # used to have this but caused double ticks
        if(self.BHdebug == 1):
            print('basenode: ', self.Name, " ticked ")
        #BH count the ticks
        self.N_ticks_all += 1
        status = self.tick(tick)
        #BH count the total cost 
        tick.blackboard.inc('TotalCost',self.Cost)
        
        if(self.BHdebug == 1):
            if(status == b3.SUCCESS):
                print("basenode: ", self.Name, " SUCCESS ")
            elif(status == b3.FAILURE):
                print("basenode: ", self.Name, " FAIL")
        
        # BH keep track of successful ticks
        if(status == b3.SUCCESS):
            self.N_success += 1
            self.N_suc2[self.state]   += 1
            if(tick.tree.log_flag > 0):
                tick.tree.log_file.write('S '+self.Name+'\n')
        if(status == b3.FAILURE and tick.tree.log_flag > 1):
                tick.tree.log_file.write('F '+self.Name+'\n')

        return status

    def _close(self, tick):
        tick._close_node(self)
        tick.blackboard.set('is_open', False, tick.tree.id, self.id)
        self.close(tick)

    def _exit(self, tick):
        tick._exit_node(self)
        self.exit(tick)

    def enter(self, tick): pass
    def open(self, tick): pass
    def tick(self, tick): pass
    def close(self, tick): pass
    def exit(self, tick): pass
