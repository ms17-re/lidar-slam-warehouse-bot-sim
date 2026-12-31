"""Pure goal state transitions, including asynchronous cancellation."""
from dataclasses import dataclass

@dataclass
class GoalState:
    state: str='idle'
    reason: str=''

    def request(self):
        if self.state not in ('idle','succeeded','rejected','aborted','canceled','timeout'):
            raise RuntimeError('A previous goal is unresolved')
        self.state='requesting'; self.reason=''

    def accepted(self,accepted):
        if self.state!='requesting': raise RuntimeError('Unexpected acknowledgement')
        self.state='executing' if accepted else 'rejected'

    def cancel(self,reason):
        if self.state!='executing': raise RuntimeError('Only an executing goal can be canceled')
        self.reason=reason; self.state='canceling'

    def terminal(self,status):
        if self.state not in ('executing','canceling'): raise RuntimeError('Unexpected terminal result')
        if self.state=='canceling':
            self.state='timeout' if self.reason=='timeout' else 'canceled'
        else:
            self.state={4:'succeeded',5:'canceled',6:'aborted'}.get(status,'aborted')
        return self.state
