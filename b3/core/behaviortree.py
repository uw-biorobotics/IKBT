import b3
import uuid
import itertools

__all__ = ['BehaviorTree']

class BehaviorTree(object):
    def __init__(self):
        self.id = str(uuid.uuid1())
        self.title = 'Behavior3'
        self.description = ''
        self.properties = {}
        self.root = None
        self.debug = None
        self.tick_count = 0
        self.log_flag = 0       # write a log of node results 1 = SUCCESS only 2 = both S+F
        self.log_file = None    # file object

    def tick(self, target, blackboard):

        self.tick_count += 1
        # Create the TICK object
        tick = b3.Tick()
        tick.target = target
        tick.blackboard = blackboard
        tick.tree = self
        tick.debug = self.debug

        # Tick node
        state = self.root._execute(tick)
        
        ###  BH Hacks
        #if state != b3.RUNNING:
	  #if state == b3.SUCCESS: 
	    #print "Root node SUCCESS!!!"
	  #if state == b3.FAILURE:
    	    #print "Root node FAILURE!!!"
 	  
	  
	##  BH:    code below nonfunctional with "RUNNING" nodes
	##        and largely commented out  
        # Close node from last tick, if needed
        last_open_nodes = blackboard.get('open_nodes', self.id)
        curr_open_nodes = tick._open_nodes

        start = 0
        #for node1, node2 in itertools.izip(last_open_nodes, curr_open_nodes):
            #start += 1
            #if node1 != node2:
                #break

        ## - close nodes
        #for i in xrange(len(last_open_nodes)-1, start-1, -1):
            #last_open_nodes[i]._close(tick);

        # Populate blackboard
        blackboard.set('open_nodes', curr_open_nodes, self.id)
        blackboard.set('node_count', tick._node_count, self.id)
        
        return state
        #return state
      